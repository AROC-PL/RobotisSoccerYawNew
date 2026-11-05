#!/usr/bin/env python3
"""Field referee (Webots supervisor) untuk simulasi RoboCup OP3.

Tugas:
  1. Bola keluar lapangan (bidang bermain 9 m x 6 m) -> langsung
     dikembalikan ke titik tengah lapangan.
  2. Posisi awal / kickoff: robot berdiri di dekat garis kotak penalty
     sendiri dan menghadap ke gawang musuh.
"""

import sys
import time

from controller import Supervisor

# ---------------- Konstanta lapangan (SPL/KidSize 9 m x 6 m) --------------
FIELD_HALF_LENGTH_X = 4.5      # garis gawang / ujung lapangan bermain
FIELD_HALF_WIDTH_Y = 3.0       # garis samping
OUT_OF_FIELD_Z = -0.2          # jaring pengaman kalau bola jatuh menembus lantai
BALL_RADIUS = 0.07
BALL_CENTER_POSITION = [0.0, 0.0, BALL_RADIUS]

# ---------------- Posisi awal / kickoff -----------------------------------
# Maju dari garis kotak penalty (x = -2.5) menuju tengah lapangan (x = 0).
KICKOFF_POSITION = [-1.0, 0.0, 0.28266467546024465]
# Gawang musuh (kuning) ada di x = +4.5, jadi arah hadap = +X = rotasi nol.
KICKOFF_ROTATION = [0.0, 0.0, 1.0, 0.0]

BALL_DEF = "BALL"
ROBOT_DEF = "OP3"

CONNECT_MAX_ATTEMPTS = 20
CONNECT_RETRY_DELAY = 1.0

# Console Webots tidak selalu diteruskan ke terminal ROS, jadi semua pesan
# juga ditulis ke file ini supaya mudah dicek.
LOG_PATH = "/tmp/op3_field_referee.log"


def log(message):
    line = "[field_referee] %s" % message
    print(line, flush=True)
    try:
        with open(LOG_PATH, "a") as log_file:
            log_file.write(line + "\n")
    except OSError:
        pass


def connect():
    for attempt in range(1, CONNECT_MAX_ATTEMPTS + 1):
        try:
            return Supervisor()
        except (Exception, SystemExit) as error:
            log("menunggu koneksi Webots (%d/%d): %s" % (attempt, CONNECT_MAX_ATTEMPTS, error))
            time.sleep(CONNECT_RETRY_DELAY)
    raise RuntimeError("tidak dapat terhubung ke Webots sebagai supervisor")


def place_kickoff(robot_node):
    robot_node.getField("translation").setSFVec3f(KICKOFF_POSITION)
    robot_node.getField("rotation").setSFRotation(KICKOFF_ROTATION)
    robot_node.setVelocity([0.0] * 6)
    log("kickoff: robot ke [%.2f, %.2f, %.2f] menghadap gawang musuh"
        % (KICKOFF_POSITION[0], KICKOFF_POSITION[1], KICKOFF_POSITION[2]))


def ball_is_out(ball_node):
    x, y, z = ball_node.getPosition()
    return abs(x) > FIELD_HALF_LENGTH_X or abs(y) > FIELD_HALF_WIDTH_Y or z < OUT_OF_FIELD_Z


def reset_ball_to_center(ball_node):
    ball_node.getField("translation").setSFVec3f(BALL_CENTER_POSITION)
    ball_node.resetPhysics()
    ball_node.setVelocity([0.0] * 6)
    log("bola keluar lapangan -> dikembalikan ke titik tengah")


def main():
    try:
        open(LOG_PATH, "w").close()
    except OSError:
        pass
    supervisor = connect()
    timestep = int(supervisor.getBasicTimeStep())

    ball_node = supervisor.getFromDef(BALL_DEF)
    robot_node = supervisor.getFromDef(ROBOT_DEF)

    if ball_node is None:
        log("PERINGATAN: node DEF %s tidak ada, reset bola nonaktif" % BALL_DEF)
    if robot_node is None:
        log("PERINGATAN: node DEF %s tidak ada, pose kickoff nonaktif" % ROBOT_DEF)

    kickoff_done = False

    while supervisor.step(timestep) != -1:
        if not kickoff_done and robot_node is not None:
            place_kickoff(robot_node)
            kickoff_done = True

        if ball_node is not None and ball_is_out(ball_node):
            reset_ball_to_center(ball_node)


if __name__ == "__main__":
    main()
    sys.exit(0)
