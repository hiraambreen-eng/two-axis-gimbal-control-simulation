import json
import math
from pathlib import Path
import tempfile
import unittest

from benchmark import hashes, fingerprint
from cli import export_csv
from drawings import sweep
from gimbal import (D, ROOT, Scenario, command, gains, gravity, inverse, mechanics, metrics,
                    multiply, rk4, rotation, saturation, simulate, transform)


class GimbalTests(unittest.TestCase):
    def test_unit_inertia(self):
        self.assertAlmostEqual(mechanics()["payload_inertia"],2.5e-5)

    def test_mechanical_geometry(self):
        self.assertEqual(mechanics()["side_clearance_mm"],5)
        self.assertEqual(mechanics()["platform_gap_mm"],3)
        self.assertGreaterEqual(sweep()[0],5)
        self.assertLess(sweep()[0]-5,.001)
        base=D["base"]
        self.assertEqual(len(base["hole_xy"]),4)
        self.assertTrue(all(35-max(abs(x),abs(y))>base["hole_diameter"]/2 for x,y in base["hole_xy"]))

    def test_identity(self):
        self.assertEqual(rotation(0,0),((1,0,0),(0,1,0),(0,0,1)))

    def test_orthogonal_positive_determinant(self):
        a,b,c=rotation(.8,-.4)
        for u,v in ((a,b),(a,c),(b,c)):
            self.assertAlmostEqual(sum(x*y for x,y in zip(u,v)),0)
        det=sum(a[i]*(b[(i+1)%3]*c[(i+2)%3]-b[(i+2)%3]*c[(i+1)%3]) for i in range(3))
        self.assertAlmostEqual(det,1)

    def test_known_boresight(self):
        v=multiply(rotation(math.pi/2,math.pi/6),(1,0,0))
        self.assertAlmostEqual(v[0],0)
        self.assertAlmostEqual(v[1],math.sqrt(3)/2)
        self.assertAlmostEqual(v[2],.5)

    def test_inverse(self):
        y,p=inverse(multiply(rotation(.6,.2),(1,0,0)))
        self.assertAlmostEqual(y,.6)
        self.assertAlmostEqual(p,.2)

    def test_unreachable(self):
        for direction in ((0,0,1),(-1,0,0),(0,0,0)):
            with self.assertRaises(ValueError):
                inverse(direction)

    def test_transform_origin(self):
        self.assertEqual([row[-1] for row in transform(.3,.2)],[0,0,48,1])

    def test_gravity(self):
        self.assertEqual(gravity(.3,0),0)
        self.assertAlmostEqual(gravity(0,.002),-.0023544)

    def test_equilibrium(self):
        run=simulate(Scenario("zero",0,0,seconds=1),gains())
        self.assertTrue(all(row["q"]==[0,0] and row["v"]==[0,0] for row in run["rows"]))

    def test_constant_torque(self):
        q,v=.2,.3
        a=.005/.0003
        for _ in range(20):
            q,v=rk4(q,v,.01,lambda *_:a)
        self.assertAlmostEqual(q,.2+.3*.2+a*.2**2/2,places=12)
        self.assertAlmostEqual(v,.3+a*.2,places=12)

    def test_torque_saturation(self):
        self.assertEqual(saturation(.2,.06),.06)
        self.assertEqual(saturation(-.2,.06),-.06)

    def test_antiwindup(self):
        _,applied,integral,blocked=command(2,0,0,(1,.1,1),.1)
        self.assertEqual((applied,integral,blocked),(.1,0,True))
        self.assertLess(command(-.1,0,.2,(.1,.1,1),.1)[2],.2)

    def test_parameter_and_limit_validation(self):
        for case in (Scenario("bad",91,0),Scenario("bad",0,0,inertia=0)):
            with self.assertRaises(ValueError):
                simulate(case,gains())

    def test_reset_and_determinism(self):
        case=Scenario("repeat",25,-10,seconds=1)
        a=simulate(case,gains(integral=1))
        self.assertEqual(a,simulate(case,gains(integral=1)))
        self.assertEqual(a["rows"][0]["integral"],[0,0])

    def test_step_metrics(self):
        case=Scenario("step",20,0,seconds=2)
        stats=metrics(simulate(case,gains()),case,0)
        self.assertGreater(stats["rise_s"],0)
        self.assertIsNotNone(stats["settling_s"])

    def test_nonsettling_and_sine(self):
        case=Scenario("no-control",20,0,seconds=1)
        self.assertIsNone(metrics(simulate(case,[(0,0,0)]*2),case,0)["settling_s"])
        sine=Scenario("sine",20,0,seconds=1,sinusoid=True)
        self.assertIsNone(metrics(simulate(sine,gains()),sine,0)["rise_s"])

    def test_export_and_protocol(self):
        frozen=json.loads((ROOT/"frozen.json").read_text())
        self.assertEqual(frozen["sha256"],fingerprint(frozen["protocol"]))
        self.assertEqual(frozen["protocol"]["code"],hashes())
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            file=Path(folder)/"trace.csv"
            export_csv(file,simulate(Scenario("zero",0,0,seconds=1),gains())["rows"])
            self.assertEqual(len(file.read_text().splitlines()),102)
            with self.assertRaises(FileExistsError):
                export_csv(file,[])


if __name__=="__main__":
    unittest.main()
