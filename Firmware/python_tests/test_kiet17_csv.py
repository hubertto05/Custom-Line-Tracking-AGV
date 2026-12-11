import csv
import io
from pathlib import Path
import queue
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import agv_line_run as logger
from agv_monitor import Monitor


class Kiet17Csv(unittest.TestCase):
    def test_battery_columns_append_after_original_one_hundred(self):
        stream=io.StringIO();writer=logger.TelemetryCsvWriter(stream,'FULL')
        self.assertTrue(writer.accept_header('#H,F,'+','.join(logger.FULL_FIELDS_V9)))
        row=dict.fromkeys(logger.FULL_FIELDS_V9,0)
        row.update(t_ms=100,state=8,found=1,guide_valid=1,guide_method=1,guide_phase=2,
                   vbat_mv=12050,batt=1,sp_l_drpm=880,meas_l_drpm=870,e_pd_cmm=-215)
        self.assertIsNotNone(writer.consume('F,'+','.join(str(row[k]) for k in logger.FULL_FIELDS_V9),True))
        rows=list(csv.reader(io.StringIO(stream.getvalue())))
        legacy=logger.FULL_FIELDS_V8+logger.FULL_DERIVED_FIELDS+logger.GUIDE_DERIVED_FIELDS
        self.assertEqual(list(legacy),rows[0][:100]);self.assertEqual(104,len(rows[0]))
        mapped=dict(zip(rows[0],rows[1]))
        self.assertEqual('12.05',mapped['vbat_V']);self.assertEqual('OK',mapped['battery_state_name'])
        self.assertEqual('-2.15',mapped['e_pd_mm']);self.assertEqual('87.000000',mapped['rpmL_meas'])
        row['batt']=2
        self.assertIsNotNone(writer.consume('F,'+','.join(str(row[k]) for k in logger.FULL_FIELDS_V9),True))
        self.assertEqual('LOW',list(csv.reader(io.StringIO(stream.getvalue())))[-1][-1])
        row['batt']=9
        self.assertIsNone(writer.consume('F,'+','.join(str(row[k]) for k in logger.FULL_FIELDS_V9),True))

    def test_monitor_quit_sends_stop_and_never_starts_automatically(self):
        class Serial:
            buf=b''
            def __init__(self):self.sent=[]
            @property
            def in_waiting(self):return len(self.buf)
            def read(self,n):d,self.buf=self.buf[:n],self.buf[n:];return d
            def flush(self):pass
            def write(self,data):
                cmd=data.decode().strip();self.sent.append(cmd)
                replies={'STOP':'#OK STOP brake\r\n','TELEM 0':'#OK TELEM\r\n',
                         'STATUS':'#STATUS state=STOP error=NONE cal_line=0 cal_color=0 tcs=1 params_v=9 source=defaults\r\n'}
                self.buf+=replies[cmd].encode()
        ser=Serial();raw=io.BytesIO();csv_stream=io.StringIO();host=io.StringIO();commands=queue.Queue();commands.put('Q')
        session=Monitor(ser,raw,csv_stream,host,emit=lambda _:None);session.run(commands)
        self.assertTrue(session.stop_confirmed);self.assertNotIn('START',ser.sent)
        self.assertEqual(['STOP','TELEM 0','STATUS','STOP','STATUS'],ser.sent)

    def test_monitor_accepts_full_v9_with_split_rx(self):
        class Serial:
            def __init__(self,data):self.data=data
            in_waiting=5
            def read(self,n):d,self.data=self.data[:5],self.data[5:];return d
        row=dict.fromkeys(logger.FULL_FIELDS_V9,0);row.update(state=3,found=1,vbat_mv=12000,batt=1)
        data=('#H,F,'+','.join(logger.FULL_FIELDS_V9)+'\nF,'+','.join(str(row[k]) for k in logger.FULL_FIELDS_V9)+'\n').encode()
        ser=Serial(data);raw=io.BytesIO();out=io.StringIO()
        monitor=Monitor(ser,raw,out,io.StringIO(),emit=lambda _:None)
        while ser.data:monitor.pump()
        self.assertEqual(1,monitor.csv.rows);self.assertEqual(data,raw.getvalue())


if __name__=='__main__':unittest.main()
