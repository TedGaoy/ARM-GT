from pathlib import Path
import sys
import unittest
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'Tools'))
import analyze_static_gravity as analysis
from telemetry import Decoder


def trial(finish=True):
    lines=[];ms=10000;window=0
    for pose in range(7):
        for direction in (1,-1):
            window+=1
            for sample in range(12):
                g=[0,100+pose*50,-700+pose*50,0,40+pose*20,0]
                actual=[0,round(.8*g[1]+10+direction*20),round(.9*g[2]+10+direction*20),0,
                        round(1.5*g[4]+10+direction*20),0]
                lines.append(f'SC2 static1 seq={ms//2} ms={ms} mode=STBY_HOLD on=3F valid=3F set=3F\n')
                lines.append(f'CAL p={pose} d={direction} s=4 w={window} done={window-1} n={window-1} target=163000,104799,67050 model=1 sign=3F g='+','.join(map(str,g))+' us=4000 stack=500/900 fail=0\n')
                for i in range(6):lines.append(f'J{i+1} id={i+1} on=1 v=1 mdeg={i*10000} mrpm=0 mNm={actual[i]} age=2\n')
                ms+=200
    if finish:
        text=''.join(lines[-8:])
        text=text.replace(f'ms={ms-200}',f'ms={ms}').replace('s=4 w=14 done=13 n=13','s=6 w=14 done=14 n=14')
        lines.append(text)
    return Decoder().feed(''.join(lines).encode())


class AnalysisTests(unittest.TestCase):
    def test_bidirectional_friction_reduction_and_affine_fit(self):
        result=analysis.analyze(trial())
        self.assertTrue(result['full_round_complete'])
        self.assertEqual(result['paired_poses'],7)
        for joint,scale in ((2,.8),(3,.9),(5,1.5)):
            fit=result['candidate_fits'][str(joint)]
            self.assertAlmostEqual(fit['candidate_scale'],scale,places=6)
            self.assertAlmostEqual(fit['candidate_bias_nm'],.01,places=6)
            self.assertFalse(fit['applied'])
        self.assertAlmostEqual(result['pairs'][0]['half_direction_gap_nm'][4],.02)

    def test_unfinished_round_and_missing_direction_are_not_success(self):
        self.assertFalse(analysis.analyze(trial(False))['full_round_complete'])
        packets=[p for p in trial() if not(p.cal.get('p')=='3' and p.cal.get('d')=='-1')]
        self.assertEqual(analysis.analyze(packets)['paired_poses'],6)

    def test_old_logs_not_accepted_as_calibration(self):
        with self.assertRaises(ValueError):analysis.analyze([])

    def test_device_restart_does_not_mix_rounds(self):
        packets=trial()+trial(False)
        result=analysis.analyze(packets)
        self.assertEqual(result['session_count'],2)
        self.assertFalse(result['full_round_complete'])


if __name__=='__main__':unittest.main()
