#!/usr/bin/env python3
"""Krok 2 filmu: odtworzenie zapisanego przebiegu w Gazebo i render z ruchomej kamery.

Swiat i kostki sa te same co w przebiegu, robot jest ustawiany klatka po klatce w pozach
zapisanych przez record_run.py. Jedyna zmiana w scenie: sciany sa obnizone, zeby bylo widac
wnetrze. Render idzie osobno, dzieki czemu nagrywanie nie spowalnia samego przebiegu.

W kontenerze:  python3 render_replay.py <katalog przebiegu> <hero|full> [--every N]
Wynik:         <katalog>/<hero|full>/*.jpg (obraz), *.png (glebia [mm]) i frames.npz
"""
import argparse
import copy
import math
import os
import subprocess
import sys
import threading
import xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context

import cv2
import numpy as np
from ament_index_python.packages import get_package_share_directory
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import gaussian_filter1d

from cube_search.geometry import yaw_from_quat
from cube_search.search_client import load_ground_truth

WORLD = 'replay'
FPS = 30
WIDTH, HEIGHT, HFOV = 1920, 1080, 0.9
WALL_HEIGHT = 0.45          # [m], w oryginale 2.5
WHEELS = {'wheel_left_link': 0.144, 'wheel_right_link': -0.144}  # polozenie osi kola w y
WHEEL_Z = 0.023
MAP_CENTER = (6.05, -1.7)   # srodek ujecia z gory; ponizej srodka mieszkania jest podpis


def storyboard(name, t0, t1):
    """(czas filmu -> czas symulacji), (czas filmu -> kamera).

    Kamera: odleglosc, elewacja i azymut [st.], waga ujecia calego mieszkania (0 = za robotem),
    przesuniecie robota w lewo w kadrze (miejsce na panele). Azymut -90 = polnoc u gory."""
    if name == 'hero':
        clock = [(0.0, t0 + 0.2), (4.4, t0 + 11.0), (6.0, t0 + 22.0), (18.7, t1 - 1.5),
                 (19.6, t1 + 0.2), (22.5, t1 + 0.4)]
        camera = [(0.0, 1.35, 24, -38, 0, 0.17), (4.4, 2.2, 36, -80, 0, 0.17),
                  (7.0, 7.6, 54, -90, 0, 0.17), (18.4, 7.6, 54, -90, 0, 0.17),
                  (20.4, 32.5, 64, -90, 1, 0), (22.5, 32.5, 64, -90, 1, 0)]
    else:
        length = (t1 - t0 - 14.0) / 7.0  # jazda przyspieszona 7x
        clock = [(0.0, t0 + 0.2), (6.0, t0 + 11.0), (8.0, t0 + 20.0), (8.0 + length, t1 - 1.0),
                 (9.0 + length, t1 + 0.2), (13.5 + length, t1 + 0.6)]
        camera = [(0.0, 1.35, 24, -38, 0, 0.17), (6.0, 2.2, 36, -80, 0, 0.17),
                  (9.0, 5.0, 50, -90, 0, 0.17), (7.5 + length, 5.0, 50, -90, 0, 0.17),
                  (10.0 + length, 32.5, 64, -90, 1, 0), (13.5 + length, 32.5, 64, -90, 1, 0)]
    return np.array(clock, dtype=float), np.array(camera, dtype=float)


def plan_frames(name, run):
    """Czas symulacji, poza robota, katy kol i poza kamery dla kazdej klatki filmu."""
    gt = run['gt']
    clock, cam = storyboard(name, float(run['t_start']), float(run['t_end']))
    video_t = np.arange(0.0, clock[-1, 0], 1.0 / FPS)
    t = PchipInterpolator(clock[:, 0], clock[:, 1])(video_t)
    yaw = np.unwrap([yaw_from_quat(*q) for q in gt[:, 4:8]])
    robot = np.column_stack([np.interp(t, gt[:, 0], v) for v in (gt[:, 1], gt[:, 2], gt[:, 3],
                                                                 yaw)])
    wheels = np.column_stack([np.interp(t, gt[:, 0], np.unwrap(gt[:, k])) for k in (8, 9)])

    dist, elev, azim, overview, shift = (PchipInterpolator(cam[:, 0], cam[:, k])(video_t)
                                         for k in range(1, 6))
    elev, azim = np.radians(elev), np.radians(azim)
    follow = gaussian_filter1d(robot[:, :2], 0.25 * FPS, axis=0, mode='nearest')
    look = follow + overview[:, None] * (np.array(MAP_CENTER) - follow)
    yaw_c = azim + math.pi
    look = look + (shift * dist)[:, None] * np.column_stack([np.sin(yaw_c), -np.cos(yaw_c)])
    camera = np.column_stack([look[:, 0] + dist * np.cos(elev) * np.cos(azim),
                              look[:, 1] + dist * np.cos(elev) * np.sin(azim),
                              0.08 + dist * np.sin(elev), elev, yaw_c])
    return video_t, t, robot, wheels, camera, overview


# ---------------------------------------------------------------------------- scena
def static_model(name, visuals, pose='0 0 0 0 0 0'):
    model = ET.Element('model', name=name)
    ET.SubElement(model, 'static').text = '1'
    ET.SubElement(model, 'pose').text = pose
    link = ET.SubElement(model, 'link', name='link')
    for v in visuals:
        link.append(copy.deepcopy(v))
    return model


def camera_model():
    clip = '<clip><near>0.05</near><far>80</far></clip>'
    image = f'<width>{WIDTH}</width><height>{HEIGHT}</height>'
    return ET.fromstring(f'''
<model name="film"><static>1</static><pose>0 0 5 0 1 0</pose><link name="link">
  <sensor name="rgb" type="camera"><always_on>1</always_on><update_rate>0</update_rate>
    <topic>film/rgb</topic><camera><horizontal_fov>{HFOV}</horizontal_fov>
    <image>{image}<format>R8G8B8</format><anti_aliasing>8</anti_aliasing></image>{clip}
    </camera></sensor>
  <sensor name="depth" type="depth_camera"><always_on>1</always_on><update_rate>0</update_rate>
    <topic>film/depth</topic><camera><horizontal_fov>{HFOV}</horizontal_fov>
    <image>{image}<format>R_FLOAT32</format></image>{clip}</camera></sensor>
</link></model>''')


def build_world(cubes, path):
    sim = get_package_share_directory('arm05_sim')
    tb3 = get_package_share_directory('turtlebot3_gazebo')
    tree = ET.parse(os.path.join(sim, 'worlds', 'arm_house.world'))
    world = tree.getroot().find('world')
    world.set('name', WORLD)
    world.remove(world.find('gui'))
    physics = world.find('physics')
    physics.find('max_step_size').text = f'{1.0 / FPS:.6f}'
    physics.find('real_time_factor').text = '0'
    physics.find('real_time_update_rate').text = '0'
    for element in world.findall('model') + world.findall('include'):
        static = element.find('static')
        if static is None:
            static = ET.SubElement(element, 'static')
        static.text = '1'
    for visual in world.find("model[@name='arm_house']").iter('visual'):
        size, pose = visual.find('geometry/box/size'), visual.find('pose')
        x, y, z = size.text.split()
        if float(z) > WALL_HEIGHT:
            size.text = f'{x} {y} {WALL_HEIGHT}'
            pose.text = f'0 0 {WALL_HEIGHT / 2} 0 0 0'

    robot = ET.parse(os.path.join(tb3, 'models', 'turtlebot3_waffle', 'model.sdf')).getroot()
    links = {link.get('name'): link.findall('visual') for link in robot.iter('link')}
    world.append(static_model('robot', links['base_link'] + links['base_scan']))
    for name in WHEELS:
        world.append(static_model(name, links[name]))
    for i, (x, y) in cubes.items():
        sdf = os.path.join(sim, 'models', 'aruco_markers', str(i), 'model.sdf')
        visuals = list(ET.parse(sdf).getroot().iter('visual'))
        world.append(static_model(f'cube_{i}', visuals, f'{x} {y} 0 0 0 0'))
    world.append(camera_model())
    tree.write(path)
    return os.pathsep.join(os.path.join(p, 'models') for p in (sim, tb3))


# ---------------------------------------------------------------------------- render
def call_service(service, data, timeout, node=[]):  # noqa: B006
    """Wywolanie uslugi w osobnym procesie: request() z gz.transport13 blokuje sie, gdy ten sam
    proces odbiera obrazy."""
    if not node:
        node.append(Node())
    kind = WorldControl if service == 'control' else Pose_V
    ok, reply = node[0].request(f'/world/{WORLD}/{service}', kind.FromString(data), kind,
                                Boolean, timeout)
    return ok and reply.data


class Replay:
    def __init__(self, cubes, sdf_path):
        resources = build_world(cubes, sdf_path)
        env = dict(os.environ, GZ_SIM_RESOURCE_PATH=resources, GZ_PARTITION='replay')
        os.environ['GZ_PARTITION'] = 'replay'  # oddzielnie od ewentualnej drugiej symulacji
        self.server = subprocess.Popen(['gz', 'sim', '-s', '-v2', '--headless-rendering',
                                        sdf_path], env=env)
        self.services = ProcessPoolExecutor(1, mp_context=get_context('spawn'))
        self.node = Node()
        self.ready = threading.Condition()
        self.images = {}
        for topic in ('rgb', 'depth'):
            self.node.subscribe(Image, f'/film/{topic}',
                                lambda msg, key=topic: self._on_image(key, msg))
        self.step_count = 0

    def _on_image(self, key, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with self.ready:
            self.images[key] = (round(stamp * FPS), msg)
            self.ready.notify_all()

    def call(self, service, request, timeout=5000):
        return self.services.submit(call_service, service, request.SerializeToString(),
                                    timeout).result()

    def step(self, timeout):
        """Jeden krok symulacji (= jedna klatka); czeka na oba obrazy z tego kroku."""
        if not self.call('control', WorldControl(pause=True, multi_step=1)):
            return None
        self.step_count += 1
        with self.ready:
            done = self.ready.wait_for(
                lambda: all(self.images.get(k, (0,))[0] >= self.step_count
                            for k in ('rgb', 'depth')), timeout)
        return {k: v[1] for k, v in self.images.items()} if done else None

    def start(self):
        while self.server.poll() is None:  # serwer wstaje, wczytuje swiat i silnik renderujacy
            if self.call('control', WorldControl(pause=True), 1000):
                break
        if self.step(120.0) is None:
            raise RuntimeError('Gazebo nie zwrocilo obrazu')

    def render(self, robot, wheels, camera):
        request = Pose_V()

        def put(name, x, y, z, yaw, pitch):
            pose = request.pose.add()
            pose.name = name
            pose.position.x, pose.position.y, pose.position.z = x, y, z
            cy, sy, cp, sp = (math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2),
                              math.sin(pitch / 2))
            q = pose.orientation
            q.w, q.x, q.y, q.z = cy * cp, -sy * sp, cy * sp, sy * cp

        x, y, z, yaw = robot
        put('robot', x, y, z, yaw, 0.0)
        for (name, offset), angle in zip(WHEELS.items(), wheels):
            # obrot wokol osi kola, ktora nie przechodzi przez poczatek ukladu modelu
            dx, dz = -math.sin(angle) * WHEEL_Z, WHEEL_Z - math.cos(angle) * WHEEL_Z
            put(name, x + math.cos(yaw) * dx, y + math.sin(yaw) * dx, z + dz, yaw, angle)
        put('film', *camera[:3], camera[4], camera[3])
        if not self.call('set_pose_vector', request):
            raise RuntimeError('set_pose_vector odrzucone')
        images = self.step(30.0)
        if images is None:
            raise RuntimeError('brak klatki z Gazebo')
        rgb = np.frombuffer(images['rgb'].data, np.uint8).reshape(HEIGHT, WIDTH, 3)
        depth = np.frombuffer(images['depth'].data, np.float32).reshape(HEIGHT, WIDTH)
        return rgb, depth

    def close(self):
        self.services.shutdown()
        self.server.terminate()
        self.server.wait(20)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run_dir')
    parser.add_argument('story', choices=('hero', 'full'))
    parser.add_argument('--every', type=int, default=1, help='co ktora klatka (podglad)')
    args = parser.parse_args()

    run = np.load(os.path.join(args.run_dir, 'run.npz'))
    cubes = load_ground_truth(os.path.join(args.run_dir, 'ground_truth.txt'))
    video_t, t, robot, wheels, camera, overview = plan_frames(args.story, run)
    index = np.arange(0, len(t), args.every)
    out = os.path.join(args.run_dir, args.story)
    os.makedirs(out, exist_ok=True)
    np.savez(os.path.join(out, 'frames.npz'), index=index, video_t=video_t[index], t=t[index],
             robot=robot[index], camera=camera[index],
             overview=overview[index], size=(WIDTH, HEIGHT), hfov=HFOV)

    replay = Replay(cubes, os.path.join(out, 'replay.sdf'))
    try:
        replay.start()
        for n, i in enumerate(index):
            rgb, depth = replay.render(robot[i], wheels[i], camera[i])
            path = os.path.join(out, f'{i:05d}')
            cv2.imwrite(path + '.jpg', rgb[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 95])
            mm = np.nan_to_num(depth * 1000.0, nan=0.0, posinf=0.0, neginf=0.0)
            cv2.imwrite(path + '.png', np.clip(mm, 0, 65535).astype(np.uint16),
                        [cv2.IMWRITE_PNG_COMPRESSION, 1])
            if n % 50 == 0:
                print(f'klatka {n + 1}/{len(index)}', flush=True)
    finally:
        replay.close()


if __name__ == '__main__':
    sys.exit(main())
