"""Analyses share a fixed number of slots (P6-07 audit).

    python -m unittest discover -s tests -v
"""

import os
import sys
import threading
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    import main
except Exception:  # pragma: no cover - local dev without OCCT / web deps
    main = None


@unittest.skipIf(main is None, "main.py dependencies not installed")
class AnalysisSlotsTest(unittest.TestCase):
    def test_no_more_analyses_run_at_once_than_there_are_slots(self):
        lock = threading.Lock()
        running = [0]
        peak = [0]

        def slow():
            with lock:
                running[0] += 1
                peak[0] = max(peak[0], running[0])
            time.sleep(0.05)
            with lock:
                running[0] -= 1
            return "ok"

        slots = main.ANALYSIS_SLOTS._initial_value
        threads = [threading.Thread(target=main._bounded, args=(slow,)) for _ in range(slots + 4)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        self.assertEqual(peak[0], slots)
        self.assertEqual(main._bounded(lambda a: a * 2, 21), 42)


@unittest.skipIf(main is None, "main.py dependencies not installed")
class UploadSizeTest(unittest.TestCase):
    def test_an_oversize_upload_is_refused_before_it_is_read(self):
        import asyncio
        from fastapi import HTTPException

        class Big:
            filename = "part.step"
            size = main.MAX_FILE_SIZE + 1

            async def read(self):
                raise AssertionError("read the whole oversize body into memory")

        with self.assertRaises(HTTPException) as ctx:
            asyncio.run(main._read_step_upload(Big()))
        self.assertEqual(ctx.exception.status_code, 413)


if __name__ == "__main__":
    unittest.main()
