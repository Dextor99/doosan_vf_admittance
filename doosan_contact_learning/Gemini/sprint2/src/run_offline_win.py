"""Bootstrap the frozen Linux unit tests on Windows; never open hardware."""
from pathlib import Path
import unittest
from b1_xjc_win import import_posix_baseline

if __name__ == "__main__":
    import_posix_baseline("b1_tare")
    suite = unittest.defaultTestLoader.discover(str(Path(__file__).resolve().parent))
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    raise SystemExit(not result.wasSuccessful())
