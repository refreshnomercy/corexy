"""Host unit tests for K230 Stage 6 USART3 game controller."""

import importlib.util
import pathlib
import sys
import types
import unittest


def load_stage06():
    for name in ("media", "media.sensor", "media.display", "media.media"):
        sys.modules.setdefault(name, types.ModuleType(name))
    sys.modules["media.sensor"].Sensor = object
    sys.modules["media.sensor"].CAM_CHN_ID_0 = 0
    sys.modules["media.sensor"].CAM_CHN_ID_2 = 2
    sys.modules["media.display"].Display = object
    sys.modules["media.media"].MediaManager = object
    path = pathlib.Path(__file__).with_name("main.py")
    spec = importlib.util.spec_from_file_location("k230_stage06_uart_main", str(path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def fake_board():
    cells = []
    idx = 1
    for r in range(3):
        for c in range(3):
            cells.append({
                "cell": idx, "u": 250 + c * 50, "v": 100 + r * 60,
                "xm": 50.0 + c * 30.0, "ym": 120.0 - r * 30.0, "ok": True,
            })
            idx += 1
    return {"locked": True, "cells": cells}


class Stage06UartTests(unittest.TestCase):
    def setUp(self):
        self.m = load_stage06()
        self.board = fake_board()
        self.sw = [
            {"id": 1, "x": 190, "y": 100, "xm": 5.0, "ym": 130.0, "ok": True},
            {"id": 2, "x": 190, "y": 240, "xm": -1.5, "ym": 40.0, "ok": False},
        ]
        self.sb = [
            {"id": 1, "x": 420, "y": 100, "xm": 146.0, "ym": 135.0, "ok": True},
        ]

    def test_place_and_ping_and_cancel(self):
        c = self.m.UartGameController()
        self.assertEqual(c.enqueue_line("PING\r\n", 100), "PONG_NOW")
        pong = c.poll(self.board, ["."] * 9, self.sw, self.sb, 100, immediate_ping=True)
        self.assertEqual(pong, "PONG 000000000 2 1")

        self.assertIsNone(c.enqueue_line("PLACE 7 1 5\n", 200))
        reply = c.poll(self.board, ["."] * 9, self.sw, self.sb, 220)
        self.assertEqual(reply, "MOVE 7 000000000 14600 13500 8000 9000")

        self.assertEqual(c.enqueue_line("CANCEL 8\n", 300), "OK 8")

    def test_game_machine_first_and_human_check_and_cheat_fix(self):
        c = self.m.UartGameController()
        c.enqueue_line("START 1 0 5\n", 100)
        reply = None
        for t in range(100, 400, 40):
            reply = c.poll(self.board, ["."] * 9, self.sw, self.sb, t)
            if reply:
                break
        self.assertEqual(reply, "MOVE 1 000000000 14600 13500 8000 9000")

        # Robot finished placing Black at cell 5 -> DONE
        g1 = [".", ".", ".", ".", "B", ".", ".", ".", "."]
        c.enqueue_line("DONE 2\n", 500)
        reply = None
        for t in range(500, 1000, 40):
            reply = c.poll(self.board, g1, self.sw, self.sb, t)
            if reply:
                break
        self.assertEqual(reply, "WAIT 2 000010000")

        # Player cheats by moving Black from cell 5 to cell 1 -> CHECK returns FIX
        g_cheat = ["B", ".", ".", ".", ".", ".", ".", ".", "."]
        c.enqueue_line("CHECK 3\n", 1100)
        reply = None
        for t in range(1100, 1600, 40):
            reply = c.poll(self.board, g_cheat, self.sw, self.sb, t)
            if reply:
                break
        self.assertEqual(reply, "FIX 3 100000000 5000 12000 8000 9000")

        # After restoring to g1, player adds White at cell 1 -> AI responds with MOVE
        c.enqueue_line("DONE 4\n", 1700)
        for t in range(1700, 2200, 40):
            if c.poll(self.board, g1, self.sw, self.sb, t):
                break
        g_human = ["W", ".", ".", ".", "B", ".", ".", ".", "."]
        c.enqueue_line("CHECK 5\n", 2300)
        reply = None
        for t in range(2300, 2800, 40):
            reply = c.poll(self.board, g_human, self.sw, self.sb, t)
            if reply:
                break
        self.assertTrue(reply.startswith("MOVE 5 200010000 14600 13500 "))

    def test_human_first_win_and_retry(self):
        c = self.m.UartGameController()
        c.enqueue_line("START 10 1 0\n", 100)
        reply = None
        for t in range(100, 400, 40):
            reply = c.poll(self.board, ["."] * 9, self.sw, self.sb, t)
            if reply:
                break
        self.assertEqual(reply, "WAIT 10 000000000")

        # Player taps confirm without placing anything -> RETRY
        c.enqueue_line("CHECK 11\n", 500)
        reply = None
        for t in range(500, 1000, 40):
            reply = c.poll(self.board, ["."] * 9, self.sw, self.sb, t)
            if reply:
                break
        self.assertEqual(reply, "RETRY 11 000000000")

        # Human wins with 3 Blacks in top row -> END state=4
        c.ref_grid = ["B", "B", ".", "W", "W", ".", ".", ".", "."]
        g_win = ["B", "B", "B", "W", "W", ".", ".", ".", "."]
        c.enqueue_line("CHECK 12\n", 1100)
        reply = None
        for t in range(1100, 1600, 40):
            reply = c.poll(self.board, g_win, self.sw, self.sb, t)
            if reply:
                break
        self.assertEqual(reply, "END 12 111220000 4")

    def test_early_human_placement_before_done_still_advances(self):
        c = self.m.UartGameController()
        c.robot = "W"
        c.human = "B"
        # 2 Whites (1,3) and 3 Blacks (5,7,9) already in ref_grid because human placed early
        g = ["W", ".", "W", ".", "B", ".", "B", ".", "B"]
        c.ref_grid = list(g)
        c.enqueue_line("CHECK 55\n", 100)
        reply = None
        for t in range(100, 600, 40):
            reply = c.poll(self.board, g, self.sw, self.sb, t)
            if reply:
                break
        # AI must immediately play winning White at cell 2 (80.0, 120.0) instead of RETRY!
        self.assertEqual(reply, "MOVE 55 202010101 500 13000 8000 12000")


if __name__ == "__main__":
    unittest.main(verbosity=2)
