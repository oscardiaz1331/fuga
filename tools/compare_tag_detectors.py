#!/usr/bin/env python3
"""Compara la pose del tag de AprilTagFinder (opencv) con la de apriltag_ros.

Necesita los dos detectores a la vez: bringup ... detector:=both. Así
AprilTagFinder publica exit_tag y apriltag_ros exit_tag_ros, los dos
respecto a camera_optical_frame y con la hora de la imagen.

Solo compara detecciones de la misma imagen (misma hora en las dos TF). Con
el robot quieto delante de un tag:

    source install/setup.bash
    python3 tools/compare_tag_detectors.py --samples 50

La posición se compara directamente: el origen es el centro del tag en los
dos. La orientación no: cada detector usa su convenio de ejes para el tag, y
entre ellos hay un giro fijo de 90° o 180°. El script busca ese giro (el que
mejor encaja de los 24 que alinean ejes), lo indica, y la diferencia que
queda después de descontarlo es el error real.
"""

import argparse
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from tf2_msgs.msg import TFMessage


def rotation_matrix(q):
    """Matriz de rotación de un cuaternión geometry_msgs (x, y, z, w)."""
    x, y, z, w = q.x, q.y, q.z, q.w
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def angle_deg(r):
    """Ángulo (grados) de la rotación r."""
    return np.degrees(np.arccos(np.clip((np.trace(r) - 1.0) / 2.0, -1.0, 1.0)))


def axis_angle(axis, deg):
    """Matriz de rotación de deg grados alrededor de axis (Rodrigues)."""
    k = np.asarray(axis, dtype=float)
    k /= np.linalg.norm(k)
    a = np.radians(deg)
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * kx + (1 - np.cos(a)) * kx @ kx


def axis_aligned_rotations():
    """Los 24 giros que llevan ejes a ejes, con su descripción."""
    candidates = [('ninguno (mismos ejes)', np.eye(3))]
    for name, axis in (('x', (1, 0, 0)), ('y', (0, 1, 0)), ('z', (0, 0, 1))):
        for deg in (90, 180, 270):
            candidates.append((f'{deg}° alrededor de {name}', axis_angle(axis, deg)))
    for axis in ((1, 1, 0), (1, -1, 0), (1, 0, 1), (1, 0, -1), (0, 1, 1), (0, 1, -1)):
        candidates.append((f'180° alrededor de {axis}', axis_angle(axis, 180)))
    for axis in ((1, 1, 1), (-1, 1, 1), (1, -1, 1), (1, 1, -1)):
        for deg in (120, 240):
            candidates.append((f'{deg}° alrededor de {axis}', axis_angle(axis, deg)))
    return [(name, np.round(r)) for name, r in candidates]


class Sampler(Node):
    """Escucha /tf y empareja las detecciones de los dos detectores por hora.

    Escucha /tf directamente y no usa un Buffer de tf2 porque con el Buffer
    solo se puede pedir la última de cada una, y si un detector procesa más
    lento que el otro va siempre una imagen por detrás y nunca coinciden.
    Aquí se guardan las de los últimos segundos y se cruzan por hora.
    """

    kKeep = 200  # detecciones pendientes de emparejar que se guardan por frame

    def __init__(self, camera, ours, ref):
        super().__init__('compare_tag_detectors')
        self.camera, self.ours, self.ref = camera, ours, ref
        self.pending = {ours: {}, ref: {}}  # frame -> {(sec, nanosec): (t, R)}
        self.samples = []  # (t_ours, R_ours, t_ref, R_ref)
        # Para explicar por qué no hay muestras, si no las hay
        self.count = {ours: 0, ref: 0}
        self.parents = {ours: set(), ref: set()}
        self.stamps = {ours: [], ref: []}
        self.create_subscription(TFMessage, '/tf', self.on_tf, QoSProfile(depth=100))

    def on_tf(self, msg):
        for tf in msg.transforms:
            frame = tf.child_frame_id
            if frame not in self.pending:
                continue
            stamp = (tf.header.stamp.sec, tf.header.stamp.nanosec)
            self.count[frame] += 1
            self.parents[frame].add(tf.header.frame_id)
            self.stamps[frame] = (self.stamps[frame] + [stamp])[-5:]
            if tf.header.frame_id != self.camera:
                continue
            t = tf.transform.translation
            pose = (np.array([t.x, t.y, t.z]), rotation_matrix(tf.transform.rotation))
            other = self.ref if frame == self.ours else self.ours
            match = self.pending[other].pop(stamp, None)
            if match is None:
                pending = self.pending[frame]
                pending[stamp] = pose
                if len(pending) > self.kKeep:
                    del pending[min(pending)]
                continue
            ours, ref = (pose, match) if frame == self.ours else (match, pose)
            self.samples.append((ours[0], ours[1], ref[0], ref[1]))

    def explain(self):
        """Por qué no se ha emparejado ninguna detección."""
        missing = [f for f, n in self.count.items() if n == 0]
        if missing:
            return (f'No llega la TF de: {", ".join(missing)}. '
                    '¿detector:=both y el tag a la vista de la cámara?')
        lines = ['Llegan las dos TF pero nunca de la misma imagen.']
        for frame in (self.ours, self.ref):
            stamps = ', '.join(f'{s}.{ns:09d}' for s, ns in self.stamps[frame])
            lines.append(f'  {frame}: {self.count[frame]} msgs, respecto a '
                         f'{sorted(self.parents[frame])}, últimas horas: {stamps}')
        if any(self.camera not in p for p in self.parents.values()):
            lines.append(f'  Alguna no es respecto a {self.camera}: usa --camera')
        return '\n'.join(lines)


def stats(values):
    v = np.asarray(values)
    return f'{v.mean():7.2f} ± {v.std():5.2f}  (máx {np.abs(v).max():.2f})'


def report(samples, ours, ref):
    d_cm = np.array([(t_o - t_r) * 100.0 for t_o, _, t_r, _ in samples])
    dist = np.array([np.linalg.norm(t_r) for _, _, t_r, _ in samples])
    # Orientación de ours vista desde ref
    rel = [r_r.T @ r_o for _, r_o, _, r_r in samples]

    # Convenio: el giro de los 24 que mejor encaja en cada muestra; se queda el más votado
    candidates = axis_aligned_rotations()
    votes = [min(range(len(candidates)), key=lambda i: angle_deg(candidates[i][1].T @ r))
             for r in rel]
    best = max(set(votes), key=votes.count)
    name, conv = candidates[best]
    residual = [angle_deg(conv.T @ r) for r in rel]

    print(f'\nMuestras: {len(samples)} imágenes con detección de los dos')
    print(f'Distancia cámara-tag (apriltag_ros): {dist.mean():.2f} m '
          f'(de {dist.min():.2f} a {dist.max():.2f})')
    print(f'\nPosición: {ours} - {ref}, en cm, ejes de la cámara óptica '
          '(x derecha, y abajo, z profundidad)')
    for i, axis in enumerate('xyz'):
        print(f'  {axis}:   {stats(d_cm[:, i])}')
    print(f'  |d|: {stats(np.linalg.norm(d_cm, axis=1))}')
    print('\nOrientación')
    print(f'  Convenio de ejes: {ours} = {ref} girado {name} '
          f'({votes.count(best)} de {len(votes)} muestras)')
    print(f'  Diferencia tras descontarlo, en grados: {stats(residual)}')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--samples', type=int, default=50)
    parser.add_argument('--timeout', type=float, default=60.0, help='s')
    parser.add_argument('--camera', default='camera_optical_frame')
    parser.add_argument('--ours', default='exit_tag')
    parser.add_argument('--ref', default='exit_tag_ros')
    args = parser.parse_args()

    rclpy.init()
    node = Sampler(args.camera, args.ours, args.ref)
    print(f'Esperando {args.samples} detecciones de {args.ours} y {args.ref} '
          f'en la misma imagen (máx {args.timeout:.0f} s)...')
    start = time.monotonic()
    try:
        while len(node.samples) < args.samples and time.monotonic() - start < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass

    if node.samples:
        report(node.samples, args.ours, args.ref)
    else:
        print('Ninguna muestra. ' + node.explain())
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
