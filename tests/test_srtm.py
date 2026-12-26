"""Recovery of invalid terrain cache entries and atomic tile downloads."""
import io
import itertools
import os
from pathlib import Path
import pickle
import sys
import tempfile
import unittest
from unittest import mock
import zipfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from MAVProxy.modules.lib import srtm


class InlineProcess:
    def __init__(self, target, args):
        self.target = target
        self.args = args

    def start(self):
        self.target(*self.args)

    def is_alive(self):
        return False


class SRTMCacheTests(unittest.TestCase):
    filename = 'S36E148.hgt.zip'
    latitude = -35.27845654154013
    longitude = 148.95347139693465

    @classmethod
    def setUpClass(cls):
        cls.samples = (600).to_bytes(2, 'big', signed=True) * (1201 * 1201)
        cls.valid_zip = cls.make_zip(cls.samples)

    @staticmethod
    def make_zip(samples, compression=zipfile.ZIP_DEFLATED):
        output = io.BytesIO()
        with zipfile.ZipFile(output, 'w', compression=compression) as archive:
            archive.writestr('S36E148.hgt', samples)
        return output.getvalue()

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.cachedir = Path(directory.name)
        self.tilepath = self.cachedir / self.filename
        self.downloader = srtm.SRTMDownloader(cachedir=str(self.cachedir))
        self.downloader.filelist = {(-36, 148): ('Australia/', self.filename)}
        Path(self.downloader.filelist_file).write_bytes(pickle.dumps(self.downloader.filelist))
        for mapping in (srtm.childTileDownload, srtm.childFileListDownload):
            patch = mock.patch.dict(mapping, clear=True)
            patch.start()
            self.addCleanup(patch.stop)
        patch = mock.patch.object(srtm.mp_util, 'child_close_fds')
        patch.start()
        self.addCleanup(patch.stop)

    def test_cached_http_error_is_replaced_and_elevation_recovers(self):
        self.tilepath.write_bytes(b'<html><title>404 Not Found</title></html>')
        with mock.patch.object(srtm.multiproc, 'Process', side_effect=InlineProcess) as process, \
                mock.patch.object(self.downloader, 'getURIWithRedirect', return_value=self.valid_zip) as fetch:
            self.assertEqual(self.downloader.getTile(-36, 148), 0)
            tile = self.downloader.getTile(-36, 148)
            self.assertEqual(tile.getAltitudeFromLatLon(self.latitude, self.longitude), 600)
            process.assert_called_once()
            fetch.assert_called_once_with('/SRTM3/Australia/' + self.filename)
        self.assertEqual(self.tilepath.read_bytes(), self.valid_zip)

    def test_corrupt_zip_payload_is_replaced(self):
        contents = bytearray(self.make_zip(self.samples, zipfile.ZIP_STORED))
        # Damage a sample while leaving the ZIP structure intact (CRC failure).
        contents[30 + len('S36E148.hgt')] ^= 1
        self.tilepath.write_bytes(contents)
        with mock.patch.object(srtm.multiproc, 'Process', side_effect=InlineProcess), \
                mock.patch.object(self.downloader, 'getURIWithRedirect', return_value=self.valid_zip):
            self.assertEqual(self.downloader.getTile(-36, 148), 0)
            self.assertIsInstance(self.downloader.getTile(-36, 148), srtm.SRTMTile)

    def test_invalid_cache_does_not_download_offline(self):
        self.tilepath.write_bytes(b'bad tile')
        self.downloader.offline = 1
        with mock.patch.object(srtm.multiproc, 'Process') as process:
            self.assertEqual(self.downloader.getTile(-36, 148), 0)
            process.assert_not_called()
        self.assertEqual(self.tilepath.read_bytes(), b'bad tile')

    def test_failed_download_preserves_existing_cache(self):
        for response in (None, b'<html>error</html>', self.valid_zip[:100],
                         self.make_zip(self.samples + b'x')):
            with self.subTest(response_size=None if response is None else len(response)):
                self.tilepath.write_bytes(self.valid_zip)
                with mock.patch.object(self.downloader, 'getURIWithRedirect', return_value=response), \
                        mock.patch('builtins.print'):
                    self.downloader.downloadTile('Australia/', self.filename)
                self.assertEqual(self.tilepath.read_bytes(), self.valid_zip)
                self.assertEqual(list(self.cachedir.glob('*.tmp')), [])

    def test_replacement_is_validated_before_becoming_visible(self):
        self.tilepath.write_bytes(b'old invalid tile')
        replace = os.replace

        def check_replace(source, destination):
            self.assertEqual(self.tilepath.read_bytes(), b'old invalid tile')
            tile = srtm.SRTMTile(source, -36, 148)
            self.assertEqual(tile.getAltitudeFromLatLon(self.latitude, self.longitude), 600)
            replace(source, destination)

        with mock.patch.object(self.downloader, 'getURIWithRedirect', return_value=self.valid_zip), \
                mock.patch.object(srtm.os, 'replace', side_effect=check_replace) as publish:
            self.downloader.downloadTile('Australia/', self.filename)
            publish.assert_called_once()
        self.assertEqual(self.tilepath.read_bytes(), self.valid_zip)
        self.assertEqual(list(self.cachedir.glob('*.tmp')), [])


class SRTMFileListTests(unittest.TestCase):
    """A tile that is missing from the file list is only ocean if the list is complete."""
    finland = (62, 25)
    ocean = (0, -30)

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.cachedir = Path(directory.name)
        self.downloader = srtm.SRTMDownloader(cachedir=str(self.cachedir))
        for mapping in (srtm.childTileDownload, srtm.childFileListDownload, srtm.fileListAttemptTime):
            patch = mock.patch.dict(mapping, clear=True)
            patch.start()
            self.addCleanup(patch.stop)
        patch = mock.patch.object(srtm.mp_util, 'child_close_fds')
        patch.start()
        self.addCleanup(patch.stop)

    def cache_file_list(self, max_lat, count):
        tiles = ((lat, lon) for lat in range(-max_lat, max_lat) for lon in range(-180, 180)
                 if (lat, lon) != self.ocean)
        filelist = {tile: ('Eurasia/', 'tile.hgt.zip') for tile in itertools.islice(tiles, count)}
        self.assertEqual(len(filelist), count)
        Path(self.downloader.filelist_file).write_bytes(pickle.dumps(filelist))

    def test_file_list_from_before_the_polar_tiles_is_fetched_again(self):
        # about the size of the list when the server only had tiles up to 60 degrees
        self.cache_file_list(max_lat=60, count=14600)
        with mock.patch.object(self.downloader, 'createFileList') as create:
            self.downloader.loadFileList()
            create.assert_called_once_with()
        # the altitude is unknown until then, not zero
        self.assertEqual(self.downloader.getTile(*self.finland), 0)

    def test_tile_missing_from_full_file_list_is_ocean(self):
        self.cache_file_list(max_lat=84, count=23997)
        with mock.patch.object(self.downloader, 'createFileList') as create:
            self.downloader.loadFileList()
            create.assert_not_called()
        self.assertIsInstance(self.downloader.getTile(*self.ocean), srtm.SRTMOceanTile)

    def test_file_list_without_a_small_folder_is_fetched_again(self):
        # the Misc folder has 46 of the 23997 tiles
        self.cache_file_list(max_lat=84, count=23997 + 3 - 46)
        with mock.patch.object(self.downloader, 'createFileList') as create:
            self.downloader.loadFileList()
            create.assert_called_once_with()

    def test_failed_file_list_download_is_not_retried_immediately(self):
        with mock.patch.object(srtm.multiproc, 'Process') as process, \
                mock.patch.object(srtm.time, 'monotonic') as monotonic:
            # the child process ends without writing a file list
            process.return_value.is_alive.return_value = False
            monotonic.return_value = 1000
            for _ in range(5):
                self.assertEqual(self.downloader.getTile(*self.finland), 0)
            self.assertEqual(process.call_count, 1)
            monotonic.return_value += srtm.FILELIST_RETRY_SECONDS
            self.assertEqual(self.downloader.getTile(*self.finland), 0)
            self.assertEqual(process.call_count, 2)

    def listing(self, names):
        links = ''.join('<a href="%s">%s</a>' % (name, name) for name in names)
        return '<html><head><title>Index of /SRTM3</title></head><body>%s</body></html>' % links

    def fetch_file_list(self, eurasia):
        def fetch(url):
            if url == '/SRTM3/':
                return self.listing(['Africa/', 'Eurasia/'])
            if url == '/SRTM3/Africa/':
                return self.listing(['N00E009.hgt.zip'])
            if isinstance(eurasia, Exception):
                raise eurasia
            return eurasia
        with mock.patch.object(self.downloader, 'getURIWithRedirect', side_effect=fetch):
            self.downloader.createFileListHTTP()

    def test_incomplete_file_list_is_not_cached(self):
        for failure in (None, OSError('timeout')):
            with self.subTest(failure=failure):
                self.fetch_file_list(failure)
                self.assertFalse(os.path.exists(self.downloader.filelist_file))

    def test_complete_file_list_is_cached(self):
        self.fetch_file_list(self.listing(['N62E025.hgt.zip']))
        with open(self.downloader.filelist_file, 'rb') as cached:
            filelist = pickle.load(cached)
        self.assertEqual(filelist[self.finland], ('Eurasia/', 'N62E025.hgt.zip'))
        self.assertIn((0, 9), filelist)


if __name__ == '__main__':
    unittest.main()
