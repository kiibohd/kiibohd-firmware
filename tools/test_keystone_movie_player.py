#!/usr/bin/env python3
"""Deterministic CI tests for tools/keystone_movie_player.py."""

import unittest

import keystone_movie_player as mp


class TestKeystoneMoviePlayer(unittest.TestCase):
    def test_all_three_demo_scenes_stream_and_cleanup_cleanly(self):
        for scene in ("connection-check", "comet", "two-zone-pulse"):
            clip = mp.load_demo_scene(scene)
            sim = mp.SimulatedMovieTransport(
                topology=mp.TOPOLOGY_RGB_MATRIX,
                pixel_format=mp.FMT_RGB8,
                pixel_count=115,
            )
            res = mp.stream_movie(
                sim,
                clip["frames"],
                clip["width"],
                clip["height"],
                clip["fps"],
                brightness_cap=180,
                pace=False,
            )
            self.assertEqual(res["frames_sent"], len(clip["frames"]))
            self.assertEqual(len(sim.presented_frames), len(clip["frames"]))
            self.assertFalse(sim.active)
            self.assertEqual(sim.stop_count, 1)

    def test_mono_topology_downmixes_rgb_to_bt601_luminance(self):
        sim = mp.SimulatedMovieTransport(
            topology=mp.TOPOLOGY_MONO_MATRIX,
            pixel_format=mp.FMT_MONO8,
            pixel_count=68,
        )
        frames = [[(255, 255, 255)] * 48, [(0, 0, 0)] * 48]
        res = mp.stream_movie(sim, frames, 12, 4, 30, pace=False)
        self.assertEqual(res["frames_sent"], 2)
        self.assertEqual(len(sim.presented_frames[0][1]), 68)
        self.assertTrue(all(b == 255 for b in sim.presented_frames[0][1]))
        self.assertTrue(all(b == 0 for b in sim.presented_frames[1][1]))

    def test_stop_cleanup_runs_even_on_interruption(self):
        sim = mp.SimulatedMovieTransport(pixel_count=94)

        def exploding_frames():
            yield [(255, 0, 0)] * 48
            raise KeyboardInterrupt("user Ctrl-C")

        with self.assertRaises(KeyboardInterrupt):
            mp.stream_movie(sim, exploding_frames(), 12, 4, 20, pace=False)
        self.assertEqual(len(sim.presented_frames), 1)
        self.assertFalse(sim.active)
        self.assertEqual(sim.stop_count, 1)

    def test_ergodox_lcd_streams_1bit_pages_with_per_frame_rgb16_backlight(self):
        sim = mp.SimulatedMovieTransport(
            topology=mp.TOPOLOGY_MONO_LCD,
            pixel_format=mp.FMT_MONO_1BIT_PAGE,
            pixel_count=512,
            max_fps=30,
            backlight_color_bits=48,
        )
        frames = [[(255, 0, 0)] * 48, [(0, 128, 255)] * 48]
        res = mp.stream_movie(sim, frames, 12, 4, 30, pace=False)
        self.assertEqual(res["frames_sent"], 2)
        self.assertEqual(len(sim.presented_frames[0][1]), 512)
        self.assertEqual(sim.presented_backlights[0], (255 * 257, 0, 0))
        self.assertEqual(sim.presented_backlights[1], (0, 128 * 257, 255 * 257))
        self.assertFalse(sim.active)


if __name__ == "__main__":
    unittest.main()
