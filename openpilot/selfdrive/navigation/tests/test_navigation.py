import gzip
import re
import struct
import tempfile
import threading
import time
import unittest
from contextlib import closing, contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import urllib.parse

import numpy as np
import requests

import openpilot.cereal.messaging as messaging
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.navigation.mapsd import MapsD
from openpilot.selfdrive.navigation.navd import BAIDU_REFRESH, BAIDU_RETRY, REROUTE_COUNTER_MIN, ROUTE_RESEND_PERIOD, RouteEngine, set_banner
from openpilot.selfdrive.navigation.pmtiles import PMTiles, decode_directory, tile_id
from openpilot.selfdrive.navigation.renderer import MAJOR, MEDIUM, MINOR, SIZE, STREET, TRACK, MapRenderer, draw_segments, mercator, project, stroke_widths
from openpilot.selfdrive.navigation.route import RouteTracker
from openpilot.selfdrive.navigation.tiles import LocalTiles, NoTiles, RemoteTiles, open_tiles
from openpilot.selfdrive.navigation.tests.test_baidu_route import answer as baidu_answer, line, step as baidu_step
from openpilot.selfdrive.navigation.vector_tile import decode_lines, decode_roads
from openpilot.selfdrive.road_events.tests.test_road_events import latlon

METER = 1 / 111319.49079327358  # degrees of latitude


def draw_line(image, points, intensity, width, **kwargs):
  draw_segments(image, points[:-1], points[1:], width / 2, intensity, **kwargs)


def varint(value):
  output = bytearray()
  while value > 127:
    output.append((value & 127) | 128)
    value >>= 7
  output.append(value)
  return bytes(output)


def field(number, value):
  if isinstance(value, bytes):
    return varint(number << 3 | 2) + varint(len(value)) + value
  return varint(number << 3) + varint(value)


def road_tile(crossing=None):
  # One vertical line, from (2048, 0) to (2048, 4096), and one non-road layer. With crossing='bridge' or 'tunnel',
  # a horizontal line from (1024, 2048) to (3072, 2048) at that level.
  geometry = b''.join(varint(v) for v in [9, 4096, 0, 10, 0, 8192])
  feature = field(2, b'\x00\x00') + field(3, 2) + field(4, geometry)
  roads = field(15, 2) + field(1, b'roads') + field(2, feature)
  if crossing is not None:
    geometry = b''.join(varint(v) for v in [9, 2048, 4096, 10, 4096, 0])
    roads += field(2, field(2, b'\x00\x00\x01\x01') + field(3, 2) + field(4, geometry))
  roads += field(3, b'kind') + field(3, f'is_{crossing}'.encode()) + field(4, field(1, b'minor_road')) + field(4, field(7, 1)) + field(5, 4096)
  return field(3, field(1, b'buildings')) + field(3, roads)


def make_archive(payload=None, leaf=False, run=1, max_zoom=0):
  """A PMTiles archive with one zoom-zero tile, in the root directory or in a leaf directory."""
  tile = gzip.compress(road_tile() if payload is None else payload)
  directory = gzip.compress(varint(1) + varint(0) + varint(run) + varint(len(tile)) + varint(1))
  child = directory if leaf else b''
  root = gzip.compress(varint(1) + varint(0) + varint(0) + varint(len(child)) + varint(1)) if leaf else directory
  metadata = gzip.compress(b'{"vector_layers":[{"id":"roads"}]}')
  header = bytearray(127)
  header[:8] = b'PMTiles\x03'
  offsets = [127, 127 + len(root), 127 + len(root) + len(metadata), 127 + len(root) + len(metadata) + len(child)]
  struct.pack_into('<11Q', header, 8, offsets[0], len(root), offsets[1], len(metadata), offsets[2], len(child), offsets[3], len(tile), 1, 1, 1)
  header[96:102] = bytes([1, 2, 2, 1, 0, max_zoom])
  return bytes(header + root + metadata + child + tile)


@contextmanager
def local_archive(data):
  """A PMTiles reader over in-memory bytes, bypassing the tile server."""
  source = MagicMock(size=len(data))
  source.read.side_effect = lambda offset, length: data[offset:offset + length]
  with closing(PMTiles(source)) as archive:
    yield archive


def mapbox_response(steps):
  response = MagicMock(status_code=200)
  response.json.return_value = {'routes': [{'legs': [{'steps': steps}]}]}
  return response


def route_engine(sm, pm, values, baidu_keys=None):
  params = MagicMock()
  params.get.side_effect = values.get
  params.remove.side_effect = lambda key: values.pop(key, None)
  with patch('openpilot.selfdrive.navigation.navd.Api') as api, \
       patch('openpilot.selfdrive.navigation.navd.baidu.load_keys', return_value=baidu_keys), \
       patch('openpilot.selfdrive.navigation.navd.BAIDU_COUNT_FILE', None):
    api.return_value.get_token.return_value = 'test-token'
    return RouteEngine(sm, pm, params=params)


class RangeServer(ThreadingHTTPServer):
  archive: bytes
  etag: str
  ignore_range: bool
  requests: list[dict[str, str]]


class RangeHandler(BaseHTTPRequestHandler):
  def do_GET(self):
    assert isinstance(self.server, RangeServer)
    self.server.requests.append(dict(self.headers))
    if self.headers.get('If-Match', self.server.etag) != self.server.etag:
      self.send_error(412)
      return
    if self.server.ignore_range:
      self.send_response(200)
      self.end_headers()
      return
    m = re.fullmatch(r'bytes=(\d+)-(\d+)', self.headers['Range'])
    assert m is not None
    offset, end = map(int, m.groups())
    data = self.server.archive[offset:end + 1]
    self.send_response(206)
    self.send_header('Content-Range', f'bytes {offset}-{end}/{len(self.server.archive)}')
    self.send_header('Content-Length', str(len(data)))
    self.send_header('ETag', self.server.etag)
    self.end_headers()
    self.wfile.write(data)

  def log_message(self, format: str, *args: object) -> None:  # noqa: A002  # stdlib override
    pass


class TileServerCase(unittest.TestCase):
  """Serves a leaf-directory archive over HTTP range requests, with the comma API and tile cache stubbed."""

  def setUp(self):
    self.directory = tempfile.TemporaryDirectory()
    self.addCleanup(self.directory.cleanup)
    self.cache = Path(self.directory.name) / 'navigation' / 'tiles'
    self.server = RangeServer(('127.0.0.1', 0), RangeHandler)
    self.server.archive = make_archive(leaf=True)
    self.server.etag = '"test-version"'
    self.server.ignore_range = False
    self.server.requests = []
    threading.Thread(target=self.server.serve_forever, kwargs={'poll_interval': 0.01}, daemon=True).start()
    self.addCleanup(self.server.server_close)
    self.addCleanup(self.server.shutdown)
    self.api = MagicMock()
    self.api.get_token.return_value = 'device-token'
    self.url = f'http://127.0.0.1:{self.server.server_port}/planet.pmtiles?sig=secret'
    self.api.get.return_value.json.return_value = {'url': self.url, 'expires': time.time() + 86400}  # noqa: TID251
    params = MagicMock()
    params.return_value.get.side_effect = {'DongleId': 'test-dongle', 'PrimeType': 3}.get   # hosted tiles come with prime
    for name, value in [('Api', MagicMock(return_value=self.api)), ('Params', params), ('PC', True)]:
      self.enterContext(patch(f'openpilot.selfdrive.navigation.tiles.{name}', value))
    self.enterContext(patch('openpilot.selfdrive.navigation.tiles.Paths.comma_home', return_value=self.directory.name))


class TestEndToEnd(TileServerCase):
  def test_navd_to_map_frames(self):
    """navd routes a destination over messaging; mapsd fetches tiles over HTTP and renders map frames."""
    destination = {'latitude': 0.01, 'longitude': 0}
    self.enterContext(patch('requests.get', return_value=mapbox_response([
      {'geometry': {'coordinates': [[0, -0.01], [0, 0.01]]}, 'distance': 2224, 'duration': 100, 'bannerInstructions': []}])))
    with OpenpilotPrefix():
      pm = messaging.PubMaster(['navInstruction', 'navRoute', 'gpsLocationExternal'])
      sm = messaging.SubMaster(['gpsLocation', 'gpsLocationExternal', 'navRoute'])
      values = {'NavDestination': dict(destination)}
      navd = route_engine(messaging.SubMaster(['gpsLocation', 'gpsLocationExternal']), pm, values)
      mapsd = MapsD()
      self.addCleanup(mapsd.close)

      def frame(fix=True):
        gps = messaging.new_message('gpsLocationExternal', valid=True)
        gps.gpsLocationExternal.hasFix = fix
        pm.send('gpsLocationExternal', gps)
        navd.update()
        sm.update(0)
        return mapsd.update(sm)

      image, timestamp = frame()
      # The route is centered over the white road, with the ego arrow three quarters down.
      self.assertEqual((image[128, 128], image[128, 131], image[188, 128], image[195, 128]), (128, 255, 255, 0))
      self.assertEqual(timestamp, sm.logMonoTime['gpsLocationExternal'])
      fetched = len(self.server.requests)
      tracker = mapsd.tracker
      navd.send_route()  # the same route again, as a restarted mapsd would get it
      frame()
      self.assertIs(mapsd.tracker, tracker)  # progress along it is kept
      values.pop('NavDestination')
      self.assertFalse(frame()[0].any())  # black without a route
      values['NavDestination'] = dict(destination)
      self.assertEqual(frame()[0][128, 128], 128)
      self.assertEqual(len(self.server.requests), fetched)  # the second route is served from the cache
      image, timestamp = frame(fix=False)
      self.assertFalse(image.any() or timestamp)  # black, not stale, without a fix
      self.api.get.assert_called_once()
      self.assertTrue(all('Range' in headers for headers in self.server.requests))
      self.assertTrue(all(headers['If-Match'] == self.server.etag for headers in self.server.requests[1:]))
      self.assertTrue(all(b'secret' not in p.read_bytes() for p in self.cache.iterdir()))
      # The archive is replaced on the server and the cache evicted: the next fetch fails, the map goes black,
      # and after a delay a fresh reader starts over on the new version.
      self.server.etag = '"new-version"'
      for cached in self.cache.iterdir():
        cached.unlink()
      values.pop('NavDestination')
      frame()
      values['NavDestination'] = dict(destination)
      image, timestamp = frame()
      self.assertFalse(image.any() or timestamp)
      fetched = len(self.server.requests)
      self.assertFalse(frame()[1])  # not retried yet
      self.assertEqual(len(self.server.requests), fetched)
      mapsd.retry_at = 0
      self.assertEqual(frame()[0][128, 128], 128)
      self.assertEqual((self.cache / 'version').read_text().split()[0], '"new-version"')


class TestLocalTiles(unittest.TestCase):
  def setUp(self):
    self.directory = tempfile.TemporaryDirectory()
    self.addCleanup(self.directory.cleanup)
    self.enterContext(patch('openpilot.selfdrive.navigation.tiles.PC', True))
    self.enterContext(patch('openpilot.selfdrive.navigation.tiles.Paths.comma_home', return_value=self.directory.name))
    self.remote = self.enterContext(patch('openpilot.selfdrive.navigation.tiles.RemoteTiles'))

  def test_device_archive(self):
    path = Path(self.directory.name) / 'navigation' / 'basemap.pmtiles'
    path.parent.mkdir(parents=True)
    path.write_bytes(make_archive(leaf=True))
    source = open_tiles()
    self.assertIsInstance(source, LocalTiles)
    with closing(PMTiles(source)) as archive:
      self.assertEqual(archive.get(0, 0, 0), road_tile())
    self.remote.assert_not_called()  # no account or network needed

  def test_hosted_without_archive(self):
    with patch('openpilot.selfdrive.navigation.tiles.Params') as params:
      params.return_value.get.return_value = 2  # prime lite
      self.assertIs(open_tiles(), self.remote.return_value)
      for prime in (None, 0, -2):
        params.return_value.get.return_value = prime
        with self.assertRaises(NoTiles):
          open_tiles()
    self.remote.assert_called_once()


class TestRemoteTiles(TileServerCase):
  def test_device_dongle_id(self):
    with closing(RemoteTiles()):
      pass
    self.assertEqual(self.api.get.call_args.args[0], 'v1/test-dongle/nav/tiles')

  def test_shared_cache_and_refresh(self):
    with closing(PMTiles(RemoteTiles())) as archive:
      archive.source.expires = 0  # the signed URL is refreshed before the next fetch
      self.assertEqual(archive.get(0, 0, 0), road_tile())
      self.assertEqual(archive.get(0, 0, 0), road_tile())
      self.assertEqual(self.api.get.call_count, 2)
    count = len(self.server.requests)
    with closing(PMTiles(RemoteTiles())) as archive:
      self.assertEqual(archive.get(0, 0, 0), road_tile())
    # A second reader revalidates only the header; directories and tiles are shared on disk.
    self.assertEqual(len(self.server.requests), count + 1)
    with patch('openpilot.selfdrive.navigation.tiles.CACHE_LIMIT', 1), closing(RemoteTiles()) as source:
      source.read(1, 2)  # an uncached range is downloaded, then the cache is trimmed to the limit
    self.assertEqual([p.name for p in self.cache.iterdir()], ['version'])

  def test_prefetch_merges_nearby_ranges(self):
    with patch('openpilot.selfdrive.navigation.tiles.MERGE_GAP', 16), closing(RemoteTiles()) as source:
      count = len(self.server.requests)
      source.prefetch([(20, 10), (0, 10), (60, 10), (20, 10)])
      self.assertEqual(len(self.server.requests), count + 2)  # 0-29 in one request, 60-69 in another
      self.assertEqual(self.server.requests[-2]['Range'], 'bytes=0-29')
      for offset in (0, 20, 60):
        self.assertEqual(source.read(offset, 10), self.server.archive[offset:offset + 10])
      self.assertEqual(len(self.server.requests), count + 2)

  def test_failures(self):
    with closing(PMTiles(RemoteTiles())) as archive:
      self.server.etag = '"new-version"'
      with self.assertRaisesRegex(OSError, '412'):  # the archive changed under an open reader
        archive.get(0, 0, 0)
    with closing(PMTiles(RemoteTiles())) as archive:  # a new reader starts over on the new version
      self.assertEqual(archive.get(0, 0, 0), road_tile())
    self.server.ignore_range = True
    with self.assertRaisesRegex(OSError, '200'):
      RemoteTiles()
    self.api.get.return_value.raise_for_status.side_effect = requests.HTTPError(self.url)
    with self.assertRaisesRegex(OSError, '^Unable to fetch map tiles$'):  # the signed URL stays out of the error
      RemoteTiles()


class TestRouteEngine(unittest.TestCase):
  def setUp(self):
    self.pm = MagicMock()
    self.values = {'NavDestination': {'latitude': 0, 'longitude': 0.002}, 'LanguageSetting': 'main_en'}
    self.sm = MagicMock()
    self.sm.valid = dict.fromkeys(('gpsLocation', 'gpsLocationExternal'), True)
    self.sm.logMonoTime = dict.fromkeys(self.sm.valid, time.monotonic_ns())
    self.sm.recv_time = dict.fromkeys(self.sm.valid, time.monotonic())
    self.sm.__getitem__.return_value = SimpleNamespace(hasFix=True, latitude=0, longitude=0, bearingDeg=90, speed=0)
    self.engine = route_engine(self.sm, self.pm, self.values)
    self.engine.last_position, self.engine.last_bearing = (0, 0), 90
    distance = 111.195  # Mapbox's length of 0.001 degrees at the equator
    self.response = mapbox_response([
      {'geometry': {'coordinates': [[0, 0], [0.0005, 0], [0.001, 0]]}, 'distance': distance, 'duration': 10,
       'bannerInstructions': [{'distanceAlongGeometry': 100, 'primary': {'text': 'Turn right', 'type': 'turn', 'modifier': 'right'}}]},
      {'geometry': {'coordinates': [[0.001, 0], [0.002, 0]]}, 'distance': distance, 'duration': 10, 'bannerInstructions': []},
    ])

  def last_message(self, service):
    return next(call.args[1] for call in reversed(self.pm.send.call_args_list) if call.args[0] == service)

  def load_route(self):
    with patch('requests.get', return_value=self.response) as get:
      self.engine.calculate_route((0.002, 0))
    self.engine.send_route()
    return get

  def test_request_and_instruction(self):
    get = self.load_route()
    self.assertEqual(get.call_args.args[0], 'https://api.commadotai.com/v1/nav/directions/v5/mapbox/driving-traffic/0,0;0.002,0')
    options = get.call_args.kwargs['params']
    self.assertEqual((options['access_token'], options['bearings'], options['language']), ('test-token', '90,90;', 'en'))
    self.assertEqual(len(self.last_message('navRoute').navRoute.coordinates), 5)
    self.engine.send_instruction()
    message = self.last_message('navInstruction')
    self.assertTrue(message.valid)
    instruction = message.navInstruction.to_dict()
    self.assertEqual((instruction['maneuverPrimaryText'], instruction['maneuverModifier'], instruction['timeRemaining']), ('Turn right', 'right', 20))
    self.engine.last_position = (0.0007, 0)  # on the step's second segment
    self.engine.send_instruction()
    self.assertAlmostEqual(self.last_message('navInstruction').navInstruction.timeRemaining, 13, delta=0.05)
    self.engine.last_position = (0.001, 0)  # at the maneuver
    self.engine.send_instruction()
    self.assertAlmostEqual(self.last_message('navInstruction').navInstruction.maneuverDistance, 0, delta=0.01)

  def test_banner_selection(self):
    banners = [{'distanceAlongGeometry': 100, 'primary': {'text': 'Turn right', 'type': 'turn', 'modifier': 'right'}},
               {'distanceAlongGeometry': 50, 'primary': {'text': 'Turn right'}, 'secondary': {'text': 'onto Main St'}}]
    # The last banner still ahead of the ego, else the first: 120 m, 70 m and 30 m from the maneuver.
    for distance, expected in [(120, ('Turn right', '', False)), (70, ('Turn right', '', True)), (30, ('Turn right', 'onto Main St', True))]:
      instruction = messaging.new_message('navInstruction').navInstruction
      set_banner(instruction, banners, distance)
      self.assertEqual((instruction.maneuverPrimaryText, instruction.maneuverSecondaryText, instruction.showFull), expected)

  def test_route_sent_on_change_and_periodically(self):
    sent = lambda: sum(call.args[0] == 'navRoute' for call in self.pm.send.call_args_list)  # noqa: E731
    self.sm.frame = 1
    with patch('requests.get', return_value=self.response):
      self.engine.update()  # the route to a new destination is sent once
      self.engine.update()
    self.assertEqual(sent(), 1)
    self.sm.frame = ROUTE_RESEND_PERIOD  # and again periodically, for a mapsd that started after it
    self.engine.update()
    self.assertEqual(sent(), 2)

  def test_maneuvers_and_rerouting(self):
    self.load_route()
    self.engine.last_position = (0, 0.001)  # 111 m off route: reroute after a few consecutive misses
    for _ in range(REROUTE_COUNTER_MIN):
      self.assertFalse(self.engine.should_recompute())
    self.assertTrue(self.engine.should_recompute())
    with patch('requests.get') as get:
      self.engine.recompute_route(gps_ok=False)  # but not while the GPS drifts in a tunnel
      get.assert_not_called()
    with patch('requests.get', return_value=self.response) as get:
      self.engine.recompute_route(gps_ok=True)
      self.engine.reroute_counter = REROUTE_COUNTER_MIN  # still off route, but an immediate second recompute is held back
      self.engine.recompute_route(gps_ok=True)
      self.assertEqual(get.call_count, 1)
    self.engine.last_position = (0.0012, 0)  # past the first maneuver
    self.engine.send_instruction()
    self.assertEqual(self.engine.step_idx, 1)
    self.engine.last_position = (0.00215, 0)  # 17 m past the destination: arrived, but the route is kept nearby
    self.engine.send_instruction()
    self.assertIsNotNone(self.engine.route)
    self.engine.last_position = (0.0024, 0)  # driving away from the destination
    self.engine.send_instruction()
    self.assertIsNone(self.engine.route)
    self.assertNotIn('NavDestination', self.values)

  def test_no_reroute_storm_when_slow(self):
    self.load_route()
    self.engine.nav_destination = (0.002, 0)
    self.engine.request_position = (0, 0)
    self.engine.last_position, self.engine.last_speed = (0.00005, 0.00025), 1.  # 28 m off the route, crawling in a car park
    with patch('requests.get', return_value=self.response) as get:
      for _ in range(60):
        self.engine.recompute_route(gps_ok=True)
      get.assert_not_called()
      self.engine.last_position = (0.0001, 0.0006)  # 67 m off and 50 m on from where the route was asked: worth asking
      for _ in range(REROUTE_COUNTER_MIN + 1):
        self.engine.recompute_route(gps_ok=True)
      self.assertEqual(get.call_count, 1)
      self.engine.last_speed = 10.
      for _ in range(90):  # still off: later reroutes wait longer, 10 s then 30 s then 60 s
        self.engine.recompute_route(gps_ok=True)
      self.assertEqual(get.call_count, 3)

  def test_failed_request_clears_route(self):
    self.load_route()
    self.response.raise_for_status.side_effect = requests.HTTPError('test failure')
    self.load_route()
    self.assertIsNone(self.engine.route)
    self.assertEqual(len(self.last_message('navRoute').navRoute.coordinates), 0)
    self.engine.send_instruction()
    self.assertFalse(self.last_message('navInstruction').valid)

  def test_gps_source(self):
    fixes = {'gpsLocation': SimpleNamespace(hasFix=True, latitude=1, longitude=1, bearingDeg=180, speed=0),
             'gpsLocationExternal': SimpleNamespace(hasFix=True, latitude=2, longitude=2, bearingDeg=0, speed=0)}
    self.sm.__getitem__.side_effect = fixes.get
    self.sm.logMonoTime = {'gpsLocation': 2, 'gpsLocationExternal': 1}  # replayed logs are judged by receipt time
    with patch('requests.get', return_value=self.response):
      self.engine.update()
      self.assertEqual((self.engine.last_position, self.engine.last_bearing), ((1, 1), 180))  # the newest fix wins
      self.sm.valid['gpsLocation'] = False
      self.engine.update()
      self.assertEqual(self.engine.last_position, (2, 2))  # unless it is invalid
      fixes['gpsLocationExternal'] = SimpleNamespace(hasFix=True, latitude=3, longitude=3, bearingDeg=0, speed=0)
      self.sm.recv_time = dict.fromkeys(self.sm.valid, time.monotonic() - 3)  # or stale
      self.engine.update()
      self.assertEqual(self.engine.last_position, (2, 2))


class TestBaiduRoutes(unittest.TestCase):
  """With Baidu's key file: China's roads and traffic, the traffic also for roadeventd."""

  def setUp(self):
    self.pm = MagicMock()
    self.values = {'NavDestination': {'latitude': latlon(700, -200)[0], 'longitude': latlon(700, -200)[1]}}
    self.sm = MagicMock()
    self.engine = route_engine(self.sm, self.pm, self.values, baidu_keys=('ak-test', 'sk-test'))
    lat, lon = latlon(0, 0)
    self.engine.last_position, self.engine.last_bearing, self.engine.last_speed = (lon, lat), 90, 10.
    traffic = [{'status': 1, 'geo_cnt': 10, 'distance': 200.}, {'status': 3, 'geo_cnt': 10, 'distance': 200.}]
    self.answer = baidu_answer([baidu_step(line(0, 0, 400, 0), 'A', 40., traffic), baidu_step(line(400, 0, 700, 0), 'B', 30.),
                                baidu_step(line(700, 0, 700, -200), 'C', 20.)])

  def last_message(self, service):
    return next(call.args[1] for call in reversed(self.pm.send.call_args_list) if call.args[0] == service)

  def route(self, answer=None, error=None):
    with patch('openpilot.selfdrive.navigation.navd.baidu.http_get', return_value=answer or self.answer, side_effect=error) as get, \
         patch('requests.get') as mapbox:
      self.engine.calculate_route((self.values['NavDestination']['longitude'], self.values['NavDestination']['latitude']))
      mapbox.assert_not_called()
    self.engine.send_route()
    return get

  def test_route_and_instruction(self):
    get = self.route()
    query = urllib.parse.parse_qs(urllib.parse.urlsplit(get.call_args.args[0]).query)
    destination = self.values['NavDestination']
    self.assertEqual(query['destination'][0], f"{destination['latitude']:.6f},{destination['longitude']:.6f}")
    self.assertEqual((query['coord_type'][0], query['gps_direction'][0], query['speed'][0]), ('wgs84', '90', '10.00'))
    self.engine.send_instruction()
    instruction = self.last_message('navInstruction').navInstruction
    self.assertEqual((instruction.maneuverModifier, instruction.maneuverPrimaryText), ('right', 'C'))
    self.assertAlmostEqual(instruction.maneuverDistance, 700, delta=2)
    self.assertAlmostEqual(instruction.distanceRemaining, 900, delta=3)
    traffic = self.last_message('navRouteIC').navRouteIC
    self.assertEqual(len(traffic.coordinates), len(self.last_message('navRoute').navRoute.coordinates))
    self.assertEqual([(j.start, j.length, j.status) for j in traffic.jams], [(200., 200., 3)])
    self.assertEqual(traffic.requestTime, int(self.engine.route_time * 1e9))

  def test_asked_again_for_fresh_traffic_while_moving(self):
    self.route()
    self.engine.nav_destination = (self.values['NavDestination']['longitude'], self.values['NavDestination']['latitude'])
    self.engine.reroute_counter = 0
    self.engine.recompute_hold = 0
    with patch('openpilot.selfdrive.navigation.navd.baidu.http_get', return_value=self.answer) as get:
      self.engine.recompute_route(gps_ok=True)
      get.assert_not_called()
      self.engine.route_time -= BAIDU_REFRESH
      self.engine.last_speed = 0.
      self.engine.recompute_route(gps_ok=True)
      get.assert_not_called()  # not while stopped
      self.engine.last_speed = 10.
      self.engine.recompute_route(gps_ok=True)
      get.assert_called_once()

  def test_a_failed_request_waits(self):
    self.route(error=OSError('https://api.map.baidu.com/?ak=secret'))
    self.assertIsNone(self.engine.route)
    self.assertEqual(self.engine.recompute_hold, BAIDU_RETRY)
    self.assertEqual(len(self.last_message('navRouteIC').navRouteIC.coordinates), 0)

  def drive(self, x, y, updates=1):
    lat, lon = latlon(x, y)
    self.engine.last_position = (lon, lat)
    for _ in range(updates):
      self.engine.send_instruction()

  def test_wrong_turn_on_the_last_step_reroutes(self):
    self.route()
    self.drive(420, 0)
    self.drive(715, 0)
    self.drive(700, -50)  # on the last step, 150 m before the destination
    self.assertEqual(self.engine.step_idx, len(self.engine.route) - 1)
    self.assertFalse(self.engine.should_recompute())
    self.drive(1000, -50, updates=5)  # a wrong turn: 300 m down another road
    self.assertIn('NavDestination', self.values)  # not taken for arrived
    self.assertIsNotNone(self.engine.route)
    self.assertTrue(any(self.engine.should_recompute() for _ in range(REROUTE_COUNTER_MIN + 1)))

  def test_arrived_then_driving_away(self):
    self.route()
    for x, y in ((420, 0), (715, 0), (700, -150), (700, -215)):  # 15 m past the destination
      self.drive(x, y)
    self.assertTrue(self.engine.arrived)
    self.assertFalse(self.engine.should_recompute())  # circling for a parking spot is no reroute
    self.drive(700, -260)
    self.assertNotIn('NavDestination', self.values)
    self.assertIsNone(self.engine.route)

  def test_no_next_step_while_off_route(self):
    self.route()
    self.drive(690, 300)  # far off the first step: its "along" is past its end, but the car is not on the next one
    self.assertEqual(self.engine.step_idx, 0)
    self.drive(700, -30)  # on the next step
    self.assertEqual(self.engine.step_idx, 1)

  def test_through_the_picked_route(self):
    via = latlon(400, 300)
    self.values['NavDestination'] = dict(self.values['NavDestination'], waypoints=[list(via)])
    with patch('openpilot.selfdrive.navigation.navd.baidu.http_get', return_value=self.answer) as get:
      self.engine.recompute_route(gps_ok=True)
      query = urllib.parse.parse_qs(urllib.parse.urlsplit(get.call_args.args[0]).query)
      self.assertEqual(query['waypoints'][0], f"{via[0]:.6f},{via[1]:.6f}")
      self.engine.route_time -= BAIDU_REFRESH  # kept through a refresh
      self.engine.recompute_hold = 0
      self.engine.recompute_route(gps_ok=True)
      self.assertIn('waypoints', urllib.parse.parse_qs(urllib.parse.urlsplit(get.call_args.args[0]).query))
      lat, lon = latlon(400, 250)  # 50 m from it: passed, and not asked for again
      self.engine.last_position = (lon, lat)
      self.engine.route_time -= BAIDU_REFRESH
      self.engine.recompute_hold = 0
      self.engine.recompute_route(gps_ok=True)
      self.assertEqual(get.call_count, 3)
      self.assertNotIn('waypoints', urllib.parse.parse_qs(urllib.parse.urlsplit(get.call_args.args[0]).query))
    with patch('openpilot.selfdrive.navigation.navd.baidu.http_get', side_effect=OSError('down')):  # a failed request
      self.engine.route_time -= BAIDU_REFRESH
      self.engine.recompute_hold = 0
      self.engine.recompute_route(gps_ok=True)
    self.assertIsNone(self.engine.route)
    with patch('openpilot.selfdrive.navigation.navd.baidu.http_get', return_value=self.answer) as get:
      self.engine.recompute_hold = 0
      self.engine.recompute_route(gps_ok=True)  # the retry: the passed waypoint is not asked for again
      self.assertNotIn('waypoints', urllib.parse.parse_qs(urllib.parse.urlsplit(get.call_args.args[0]).query))
      self.values['NavDestination'] = {k: v for k, v in self.values['NavDestination'].items() if k != 'waypoints'}
      self.engine.recompute_hold = 0
      self.engine.recompute_route(gps_ok=True)  # another route picked: asked at once
      self.assertEqual(get.call_count, 2)

  def test_waypoints_given_up_off_the_route(self):
    self.values['NavDestination'] = dict(self.values['NavDestination'], waypoints=[list(latlon(400, 300))])

    at = [0., 0.]

    def from_car(_):   # each answer starts where the car is, east then south to the destination
      x, y = at
      return baidu_answer([baidu_step(line(x, y, 700, y), 'A', 40.), baidu_step(line(700, y, 700, -200), 'C', 20.)])
    with patch('openpilot.selfdrive.navigation.navd.baidu.http_get', side_effect=from_car) as get:
      self.engine.recompute_route(gps_ok=True)
      for y in (-60, -120, -180):   # the driver leaves the route three times, rerouted from where the car is each time
        at[:] = [300., y]
        lat, lon = latlon(300, y)
        self.engine.last_position = (lon, lat)
        for _ in range(12):
          self.engine.recompute_route(gps_ok=True)
      queries = [urllib.parse.parse_qs(urllib.parse.urlsplit(c.args[0]).query) for c in get.call_args_list]
    self.assertEqual(['waypoints' in q for q in queries][:3], [True, True, False])   # the second reroute goes without

  def test_daily_budget(self):
    self.engine.baidu_daily.left = MagicMock(return_value=0)
    get = self.route()
    get.assert_not_called()
    self.assertIsNone(self.engine.route)

  def test_without_keys_no_traffic_message(self):
    engine = route_engine(self.sm, self.pm, self.values)
    engine.send_route()
    self.assertNotIn('navRouteIC', [call.args[0] for call in self.pm.send.call_args_list])


class TestTiles(unittest.TestCase):
  def test_pmtiles_format(self):
    self.assertEqual([tile_id(1, x, y) for x, y in [(0, 0), (0, 1), (1, 1), (1, 0)]], [1, 2, 3, 4])
    self.assertEqual(sorted(tile_id(3, x, y) for x in range(8) for y in range(8)), list(range(21, 85)))
    # IDs 5, 10; runs 3, 1; lengths 4, 6; the second offset follows the first blob.
    data = bytes([2, 5, 5, 3, 1, 4, 6, 1, 0])
    self.assertEqual(decode_directory(data), ([5, 10], [(3, 4, 0), (1, 6, 4)]))
    for invalid in (b'\x80', b'\x01\x00\x01\x01\x00', data + b'\x00'):
      with self.assertRaises(ValueError):
        decode_directory(invalid)
    with local_archive(make_archive(run=3, max_zoom=1)) as archive:  # the zoom-zero tile is also addressed by IDs 1 and 2
      self.assertEqual(archive.get(1, 0, 1), road_tile())
      self.assertIsNone(archive.get(1, 1, 1))
    with self.assertRaises(ValueError), local_archive(make_archive()[:-1]):
      pass

  def test_vector_tiles(self):
    roads = decode_roads(road_tile())
    self.assertEqual((len(roads), roads[0].kind), (1, 'minor_road'))
    np.testing.assert_array_equal(roads[0].points, [[0.5, 0], [0.5, 1]])
    lines = decode_lines([9, 20, 20, 10, 10, 0, 9, 9, 9, 10, 0, 10])
    np.testing.assert_array_equal(lines[0], [[10, 10], [15, 10]])
    np.testing.assert_array_equal(lines[1], [[10, 5], [10, 10]])
    for data in (b'\x1a\xff', b'\x00', b'\x1a\x02\x0a\x04'):
      with self.assertRaises(ValueError):
        decode_roads(data)
    for commands in ([10, 1, 1], [9, 0], [9, 0, 0, 15]):
      with self.assertRaises(ValueError):
        decode_lines(commands)


class TestRendering(unittest.TestCase):
  def test_projection(self):
    # At the equator, 64m ahead is the image center and the car is 64px below it, at 1m per pixel.
    points = mercator(np.array([[0, 0], [0, 64 * METER], [64 * METER, 0]]))
    np.testing.assert_allclose(project(points, 0, 0, 0), [[128, 192], [128, 128], [192, 192]], atol=1e-5)
    np.testing.assert_allclose(project(points, 0, 0, 90), [[128, 192], [64, 192], [128, 128]], atol=1e-5)
    pixels = project(mercator(np.array([[-179.999, 0]])), 179.999, 0, 90)  # across the antimeridian
    self.assertAlmostEqual(pixels[0, 1], 192 - 222.6389816, places=5)

  def test_strokes(self):
    image = np.zeros((SIZE, SIZE), dtype=np.uint8)
    draw_line(image, np.array([[-1000, 128], [1000, 128]]), 255, 8)
    self.assertTrue(np.all(image[128] == 255))
    draw_line(image, np.array([[128, 0], [128, 256]]), 128, 5, overlay=True)  # the grey route replaces the white road
    self.assertEqual((image[128, 128], image[128, 131]), (128, 255))
    before = image.copy()
    draw_line(image, np.array([[-1000, -1000], [-500, -500]]), 255, 5)
    np.testing.assert_array_equal(image, before)
    draw_line(image, np.array([[40, 40], [40, 40]]), 255, 5)  # a zero-length segment is still a dot
    self.assertEqual(image[40, 40], 255)

  def test_crossings(self):
    route = np.array([[0.01, 0], [0.01, 0.01]])  # off to the side, out of the way of the probes
    images = {}
    for crossing in ('bridge', 'tunnel'):
      with local_archive(make_archive(road_tile(crossing))) as archive:
        images[crossing] = MapRenderer(archive).render(0, -40 * METER, 0, route)[0]  # the crossing 40m ahead
    # The horizontal road crosses the vertical one 40px above the ego, at row 152. A bridge severs the road beneath
    # just outside its own stroke; a tunnel passes underneath untouched. The cut has butt caps, so the
    # bridge's own end is not wrapped in black.
    self.assertEqual((images['bridge'][146, 128], images['bridge'][152, 128], images['bridge'][152, 200], images['bridge'][140, 128]), (0, 255, 255, 255))
    self.assertEqual((images['tunnel'][146, 128], images['tunnel'][152, 200]), (255, 255))
    # The ground road cuts over the tunnel beneath it, and the tunnel is drawn without its casing.
    self.assertEqual((images['tunnel'][152, 133], images['tunnel'][147, 200]), (0, 0))

  def test_road_widths(self):
    # Pinned at the style zoom of 1 m per pixel: 16.26 at the equator and 15.26 at 60 degrees. Tunnels have no casing.
    styles, levels = np.array([MAJOR, MEDIUM, STREET, MINOR, TRACK, STREET]), np.array([0, 0, 0, 0, 0, -1])
    np.testing.assert_allclose(stroke_widths(16.256, styles, levels), [19.02, 15.48, 9.86, 6.70, 7.02, 7.89], atol=0.01)
    np.testing.assert_allclose(stroke_widths(15.256, styles, levels), [13.52, 10.78, 6.39, 4.16, 4.58, 4.62], atol=0.01)

  def test_route_tiles(self):
    route = np.array([[0, -0.01], [0, 0.01]])  # 2.2 km north along the prime meridian
    with local_archive(make_archive(max_zoom=15)) as archive:
      renderer = MapRenderer(archive)
      tiles = renderer.route_tiles(route)
      # Both columns beside the meridian, and the rows within the view radius of the route's ends.
      self.assertEqual({x for x, _ in tiles}, {16383, 16384})
      self.assertEqual({y for _, y in tiles}, set(range(16382, 16386)))

  def test_validity_and_display(self):
    route = np.array([[0, -0.01], [0, 0.01]])
    with local_archive(make_archive()) as archive:
      renderer = MapRenderer(archive)
      self.assertTrue(renderer.render(0, 0, 0, route)[1])
      self.assertFalse(renderer.render(0.01, 0, 0, route)[1])  # no road near the ego
      with patch.object(archive, 'get', return_value=None):  # a missing tile
        image, valid = MapRenderer(archive).render(0, 0, 0, route)
        self.assertFalse(valid)
        self.assertEqual(image[128, 128], 128)  # the route is still drawn
    with local_archive(make_archive(field(3, field(1, b'buildings')))) as archive:  # tiles without roads
      self.assertFalse(MapRenderer(archive).render(0, 0, 0, route)[1])


class TestRouteTracking(unittest.TestCase):
  def test_snap_heading_and_window(self):
    m = METER
    tracker = RouteTracker(np.array([[0, 0], [0, 200 * m], [200 * m, 200 * m]]))  # north 200m, then east 200m
    longitude, latitude, bearing = tracker.snap(3 * m, 100 * m)  # 3m right of the first leg
    self.assertAlmostEqual(tracker.progress, 100, delta=0.5)
    self.assertAlmostEqual(longitude, 0)  # lateral error removed
    self.assertAlmostEqual(latitude, 100 * m)
    self.assertAlmostEqual(bearing, 0, places=3)
    self.assertAlmostEqual(tracker.snap(0, 200 * m)[2], 45, places=2)  # at the corner the +-50m chord is mid-turn
    self.assertAlmostEqual(tracker.snap(0, 150 * m)[2], 45, places=2)  # progress never decreases
    tracker.snap(100 * m, 200 * m)  # progress 300: the window ahead no longer includes the first leg
    self.assertAlmostEqual(tracker.snap(150 * m, 200 * m)[0], 150 * m)  # so the window's offset is applied
    self.assertAlmostEqual(tracker.snap(200 * m, 200 * m)[2], 90, places=2)  # the chord clips at the route's end
    # Out and back along the same road: a fix near the far leg stays on the outbound leg within the window,
    # while a fresh tracker searches anywhere and lands on the return leg.
    route = np.array([[0, 0], [0, 1000 * m], [10 * m, 1000 * m], [10 * m, 0]])
    tracker = RouteTracker(route)
    tracker.snap(1 * m, 100 * m)
    self.assertAlmostEqual(tracker.snap(9 * m, 150 * m)[2], 0, places=3)
    self.assertAlmostEqual(tracker.progress, 150, delta=0.5)
    self.assertAlmostEqual(RouteTracker(route).snap(9 * m, 150 * m)[2], 180, places=3)


class TestDestinationdLive(unittest.TestCase):
  def test_live_route_imports_and_reads(self):
    from openpilot.selfdrive.navigation import destinationd
    with OpenpilotPrefix():
      get = destinationd.live_route()   # the real imports, as on the car
      self.assertIsNone(get())   # no navd: no route


if __name__ == '__main__':
  unittest.main()
