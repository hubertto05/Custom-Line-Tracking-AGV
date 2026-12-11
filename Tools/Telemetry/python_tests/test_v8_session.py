"""New-header run and final 100 Hz summary, with a fake UART only."""
import csv
import io
import unittest
from test_agv_line_run import logger, Scenario

HEADER='#H,F,'+','.join(logger.FULL_FIELDS_V8)
def frame(state=3,ticks=0):
    row=dict.fromkeys(logger.FULL_FIELDS_V8,0)
    row.update(t_ms=100+ticks*10,state=state,found=int(state!=10),guide_valid=1,
               vref_mmps=300 if state in (4,9) else 0,run_control_ticks=ticks,
               run_e_max_cmm=2800 if ticks else 0,run_e_ge3_ticks=1 if ticks else 0)
    return 'F,'+','.join(str(row[k]) for k in logger.FULL_FIELDS_V8)

class V8Scenario(Scenario):
    def respond(self,command,serial):
        if command=='TELEM 20 FULL':
            serial.queue(HEADER,delay=.005);serial.queue('#OK TELEM',delay=.01)
            serial.queue(frame(),delay=.06)
        elif command=='START':
            self.start_time=self.clock.now;serial.queue('#OK START',delay=.01)
            serial.queue(frame(4,1),delay=.04);serial.queue(frame(9,90),delay=.09)
            serial.queue(frame(10,100),delay=.15);serial.queue('#EVT,1100,STATE,DONE',delay=.16)
        elif command=='STATUS':
            super().respond(command,serial)
            serial.queue('#PD_RUN ticks=100 e_max_mm=28.000000 ge3_ticks=1 unknown_ticks=0',delay=.015)
        else:super().respond(command,serial)

class FinalSummary(unittest.TestCase):
    def test_final_status_captures_unsampled_peak_without_claiming_three_mm_pass(self):
        scenario=V8Scenario();raw=io.StringIO();out=io.StringIO();messages=[]
        sent=[False];ready=[False]
        def poll():
            if ready[0] and not sent[0]:sent[0]=True;return 'START'
            return None
        result=logger.run_session(scenario.serial,raw,out,poll,monotonic=scenario.clock.monotonic,
            sleep=scenario.clock.sleep,emit=messages.append,on_ready=lambda:ready.__setitem__(0,True),
            startup_timeout=1.5,command_timeout=.4,stream_timeout=.5,cleanup_timeout=.5,profile='FULL')
        self.assertTrue(result.success);self.assertTrue(result.stop_confirmed)
        self.assertTrue(any(x.startswith('#PD_RUN ticks=100') for x in messages))
        data=list(csv.DictReader(io.StringIO(out.getvalue())))
        final=next(x for x in reversed(data) if x['run_control_ticks']=='100')
        self.assertEqual('0',final['run_pd_under3_recorded'])
        self.assertEqual('28.00',final['run_e_max_mm'])
        self.assertEqual(2,scenario.serial.commands().count('STATUS'))

if __name__=='__main__':unittest.main()
