"""Replay V2 packets through the competition's actual gyro estimator."""
import unittest
from test_v2 import env, packet

def frame(i, **kwargs):
    vals = dict(tick=50*i, integral=125*i, gz=2+(i%2), ack=(i//4)&255)
    vals.update(kwargs)
    return packet(i, **vals)

class BiasTests(unittest.TestCase):
    def test_fractional_bias_and_batching(self):
        for size in (1,4,17,71):
            g,_,_=env()
            w=g['_bias_window']; w.phase=1
            data=[frame(i) for i in range(71)]
            for i in range(0,len(data),size): g['feed_imu'](b''.join(data[i:i+size]))
            m,sd,n,span=w.result
            self.assertEqual((m,n,span),(2.5,60,3000))
            self.assertAlmostEqual(sd,.5)

    def test_interrupted_or_ambiguous_stillness_must_not_pass(self):
        for case in ('rolling','servo','lost','bad','spike','noack','ttl','noise','drift','turn'):
            g,_,_=env(); w=g['_bias_window']; w.phase=1
            for i in range(71):
                kw={}
                if case=='rolling': kw['counters']=(i//15,0,0,0)
                if case=='servo' and i==55: kw['camera']='c'
                if case=='lost' and i==55: continue
                if case=='bad' and i==55: kw['flags']=1
                if case=='spike' and i==55: kw['gz']=100
                if case=='noack': kw['ack']=0
                if case=='ttl': kw['flags']=7
                if case=='noise': kw['gz']=25 if i%2 else -25
                if case=='drift': kw['integral']=400*max(0,i-40)
                if case=='turn' and i==55: kw['motion']='1'
                g['feed_imu'](frame(i,**kw))
            self.assertIsNone(w.result,case)

    def test_invalid_final_frame_revokes_pending_result(self):
        g,_,_=env(); w=g['_bias_window']; w.phase=1
        g['feed_imu'](b''.join(frame(i) for i in range(71)))
        self.assertIsNotNone(w.result)
        g['feed_imu'](frame(71,gz=150))
        self.assertIsNone(w.result)

    def test_preflight_retries_and_active_mission_fault_latches(self):
        g,_,_=env(); w=g['_bias_window']; w.phase=1
        g['_preflight_wait']=True
        g['feed_imu'](frame(0)+frame(1,flags=1))
        self.assertFalse(g['_link_fault'])
        g['feed_imu'](b''.join(frame(i) for i in range(2,74)))
        self.assertIsNotNone(w.result)
        g['_preflight_wait']=False
        g['feed_imu'](frame(74,flags=1))
        self.assertTrue(g['_link_fault'])

    def test_stop_tracking_bounded_and_slow_real_turn_retained(self):
        g,_,_=env(); w=g['_bias_window']; w.phase=2
        g['feed_imu'](b''.join(frame(i,integral=250*i,gz=5) for i in range(171)))
        self.assertEqual(g['_gyro_bias_lsb'],1)
        start=g['_dr_th']
        g['feed_imu'](b''.join(frame(i,integral=250*i,gz=5,motion='1') for i in range(171,371)))
        self.assertEqual(g['_gyro_bias_lsb'],1)
        self.assertAlmostEqual(g['_dr_th']-start,4*10*g['IMU_GYRO_SCALE'])

    def test_large_static_change_not_learned_in_race(self):
        g,_,_=env(); w=g['_bias_window']; w.phase=2
        g['feed_imu'](b''.join(frame(i,integral=550*i,gz=11) for i in range(175)))
        self.assertEqual(g['_gyro_bias_lsb'],0)

    def test_turn_rate_learning_uses_integral(self):
        g,_,_=env()
        g['feed_imu'](b''.join(frame(i,integral=80000*i,gz=0,motion=g['CMD_LEFT']) for i in range(20)))
        self.assertAlmostEqual(g['_rate_meas'][g['CMD_LEFT']],1600*g['IMU_GYRO_SCALE'])

if __name__=='__main__':
    unittest.main()
