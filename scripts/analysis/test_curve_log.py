"""Run with python -B -m unittest discover -s scripts/analysis."""
import io
import re
import socket
import unittest
from pathlib import Path

from analyze_t06_curve_log import Analyzer, parse_line, receive

ROOT = Path(__file__).resolve().parents[2]
UDP = ("steer,raw=6.1,err=5.2,dRaw=0.450,dCmd=0.300,dLim=0.300,"
       "seL=-0.01,seR=0.02,ge=0.7,imu=1,off=2,rP2=0")
LEGACY = ("[steer] raw:7.0 filt:7.0 ge:15.8 d0:0.4 diff:0.1 cap:1 max:0.1 "
          "eL:0.0 eR:0.2 imu:1 off:4 ll:13 rl:0 curve:1")


def formatted(source, prefix):
    """Exercise the format strings the C++ emitters actually use."""
    text = (ROOT / source).read_text(encoding="utf-8", errors="replace")
    fmt = text.split('"' + prefix, 1)[1].split('"', 1)[0].split("\\n")[0]
    args = tuple("Normal" if kind == "s" else 1 if kind == "d" else 0.25
                 for kind in re.findall(r"%[0-9.]*([dfs])", fmt))
    return prefix + (fmt % args)


class CurveLogTests(unittest.TestCase):
    def test_emitter_formats(self):
        for prefix in ("[steer] det:", "steer,det="):
            row = parse_line(formatted("user_app/src/my_motor.cpp", prefix))
            self.assertEqual(row.schema, "dev")
            self.assertEqual(row.command, 0.25)
        demo = "example/src/33_lq_parameter_step_tuning_demo.cpp"
        row = parse_line(formatted(demo, "[T06] Raw:"))
        self.assertEqual(row.schema, "T06")
        self.assertEqual(row.right_error, 0.2)

    def test_generations_and_limit_evidence(self):
        analyzer = Analyzer()
        for _ in range(10):
            self.assertTrue(analyzer.consume(UDP))
            self.assertTrue(analyzer.consume("2026-07 " + LEGACY))
        analyzer.consume(UDP.replace("dLim=0.300", "dLim=0.600"))
        analyzer.consume(UDP.replace("raw=6.1,err=5.2", "raw=1,err=0"))
        self.assertEqual(analyzer.stats["legacy"].events["原始 Cap 标志"], 10)
        current = analyzer.stats["dev"]
        self.assertEqual((current.samples, current.turns), (12, 11))
        self.assertEqual(current.events["差速缩小且触及动态上限"], 10)
        self.assertEqual(current.events["差速缩小但未确认触顶"], 1)
        self.assertIn("10/11", analyzer.report())

    def test_reject_incomplete_duplicate_nonfinite_and_unrelated(self):
        analyzer = Analyzer()
        for line in ("[steer] det:38", UDP.split(",rP2")[0], UDP + ",raw=1",
                     UDP.replace("6.1", "nan"), UDP.replace("imu=1", "imu=2"),
                     UDP.replace("0.450", "inf")):
            self.assertFalse(analyzer.consume(line))
        self.assertFalse(analyzer.consume("[T06_SUMMARY] samples=101"))
        self.assertEqual(analyzer.invalid, 6)
        self.assertFalse(analyzer.stats)
        analyzer.consume(UDP)
        self.assertIn("不足", analyzer.report())

    def test_udp_loopback_and_replay(self):
        saved = io.StringIO()
        analyzer = Analyzer()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as listener, \
                socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            listener.bind(("127.0.0.1", 0))
            sender.sendto(("other\nsteer,bad\n" + UDP + "\n").encode(), listener.getsockname())
            receive(listener, analyzer, 0.1, saved, "127.0.0.1")
        self.assertEqual(analyzer.invalid, 1)
        self.assertEqual(saved.getvalue(), UDP + "\n")
        self.assertEqual(parse_line(saved.getvalue()), parse_line(UDP))


if __name__ == "__main__":
    unittest.main()
