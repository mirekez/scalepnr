"""Check streaming capture for the synthesized routing CTest runner."""
import gzip
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from routing.run import routing_results, run_logged


class RoutingLogTest(unittest.TestCase):
    # Read the complete admission and clock-sink records from a compressed log.
    # Called by unittest discovery in backend.scripts.
    def test_compresses_output_before_verifying_admissions(self):
        stages = ("Clock routing", "Const routing", "Basic routing",
                  "Moving Trunks", "Fanouts routing", "Moving destinations")
        report = "routeDesign stage report: reason=complete\n" + "".join(
            f"routeDesign stage report: stage={stage}, timeout=false, "
            "time=1.250s, passes=1, tasks=3->0\n" for stage in stages)
        report += "clock routing clocks=1 sinks=3 routed=3 failed=0\n"
        with tempfile.TemporaryDirectory() as temp:
            log = Path(temp) / "routing.log.gz"
            run_logged([sys.executable, "-c",
                        "print('repeated routing diagnostic' * 4096)\n"
                        f"print({report!r}, end='')\n"
                        "print('PNR_RUN complete run=1/1 cells=4 cumulative=4 routing_s=1.250')\n"
                        "print('PNR_COMPLETE runs=1 cells=4')"], log)
            runs, sinks = routing_results(log, {"clk": 3}, 3, 4)
            self.assertEqual(sinks, 3)
            self.assertEqual(runs[0]["stages"]["Clock routing"]["seconds"], 1.25)
            with gzip.open(log, "rt") as stream:
                self.assertIn("repeated routing diagnostic", stream.read())
            self.assertLess(log.stat().st_size, 8192)

    # Preserve the failing tool's status, diagnostic tail, and complete archived output.
    # Called by unittest discovery in backend.scripts.
    def test_preserves_full_failed_output_and_bounded_terminal_tail(self):
        with tempfile.TemporaryDirectory() as temp:
            log = Path(temp) / "routing.log.gz"
            with self.assertRaisesRegex(RuntimeError, "exited 7") as error:
                run_logged([sys.executable, "-c", "import sys\nprint('early diagnostic')\n"
                            "for i in range(60): print(f'path {i}')\n"
                            "sys.stdout.flush()\nprint('terminal routing error', file=sys.stderr)\n"
                            "sys.exit(7)"], log)
            self.assertIn("terminal routing error", str(error.exception))
            self.assertNotIn("early diagnostic", str(error.exception))
            with gzip.open(log, "rt") as stream:
                self.assertIn("early diagnostic", stream.read())


if __name__ == "__main__":
    unittest.main()
