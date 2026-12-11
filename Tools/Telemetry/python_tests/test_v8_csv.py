"""Offline schema/uncertainty regression checks; never opens a UART."""
import csv
import io
import importlib.util
import pathlib
import re
import sys
import unittest

path=pathlib.Path(__file__).resolve().parents[1]/'tools/agv_line_run.py'
spec=importlib.util.spec_from_file_location('v8logger',path)
logger=importlib.util.module_from_spec(spec);sys.modules[spec.name]=logger;spec.loader.exec_module(logger)

class GuideCsv(unittest.TestCase):
    def make(self,valid=1,error=2150):
        stream=io.StringIO();writer=logger.TelemetryCsvWriter(stream,'FULL')
        self.assertTrue(writer.accept_header('#H,F,'+','.join(logger.FULL_FIELDS_V8)))
        values=dict.fromkeys(logger.FULL_FIELDS_V8,0)
        values.update(t_ms=100,state=8,found=1,vref_mmps=300,e_pd_cmm=error,
                      e_meas_cmm=error,e_raw_cmm=0,line_src=1,guide_phase=2,
                      guide_method=1 if valid else 4,guide_valid=valid,
                      omega_pd_mradps=5300,omega_mradps=2000,line_width_cmm=4200)
        row=writer.consume('F,'+','.join(str(values[k]) for k in logger.FULL_FIELDS_V8),True)
        return stream,writer,row
    def test_new_schema_preserves_unclipped_error_and_raw_vs_applied_command(self):
        stream,writer,row=self.make()
        item=next(csv.DictReader(io.StringIO(stream.getvalue())))
        self.assertEqual('21.50',item['e_pd_mm'])
        self.assertEqual('5.300000',item['omega_pd_radps'])
        self.assertEqual('2.000000',item['omega_radps'])
        self.assertEqual('0',item['under_3mm_observed'])
        self.assertEqual(1,writer.tracking_rows)
    def test_unobserved_hold_remains_in_csv_but_cannot_pass_three_mm(self):
        stream,writer,row=self.make(0,100)
        item=next(csv.DictReader(io.StringIO(stream.getvalue())))
        self.assertEqual('0',item['target_observed'])
        self.assertEqual('',item['under_3mm_observed'])
        self.assertEqual('1',item['tracking_valid'])
        self.assertEqual(1,writer.rows)
    def test_exact_three_mm_is_not_strictly_under_three(self):
        stream,writer,row=self.make(1,300)
        item=next(csv.DictReader(io.StringIO(stream.getvalue())))
        self.assertEqual('0',item['under_3mm_observed'])
    def test_schema_change_mid_file_is_rejected(self):
        stream,writer,row=self.make()
        self.assertFalse(writer.accept_header('#H,F,'+','.join(logger.FULL_FIELDS)))
    def test_v8_has_one_hundred_distinct_columns(self):
        stream,writer,row=self.make()
        header=next(csv.reader(io.StringIO(stream.getvalue())))
        self.assertEqual(100,len(header));self.assertEqual(100,len(set(header)))
    def test_header_matches_compiled_firmware_source(self):
        source=(pathlib.Path(__file__).resolve().parents[1]/'protocol_reference/telemetry.c').read_text(encoding='utf8')
        native=re.search(r'hdr_full\[\]="([^"]+)"',source).group(1).split(',')[2:]
        self.assertEqual(tuple(native),logger.FULL_FIELDS_V9)
    def test_historical_unknown_tick_prevents_clean_current_sample_from_passing(self):
        stream=io.StringIO();writer=logger.TelemetryCsvWriter(stream,'FULL');writer.accept_header('#H,F,'+','.join(logger.FULL_FIELDS_V8))
        values=dict.fromkeys(logger.FULL_FIELDS_V8,0);values.update(t_ms=100,state=4,found=1,guide_valid=1,
            vref_mmps=300,run_control_ticks=10,run_guide_unknown_ticks=1)
        writer.consume('F,'+','.join(str(values[k]) for k in logger.FULL_FIELDS_V8),True)
        self.assertEqual('0',next(csv.DictReader(io.StringIO(stream.getvalue())))['run_pd_under3_recorded'])
    def test_fault_state_never_passes_recorded_threshold(self):
        stream=io.StringIO();writer=logger.TelemetryCsvWriter(stream,'FULL');writer.accept_header('#H,F,'+','.join(logger.FULL_FIELDS_V8))
        values=dict.fromkeys(logger.FULL_FIELDS_V8,0);values.update(t_ms=100,state=12,err=1,found=1,guide_valid=1,run_control_ticks=10)
        writer.consume('F,'+','.join(str(values[k]) for k in logger.FULL_FIELDS_V8),True)
        self.assertEqual('0',next(csv.DictReader(io.StringIO(stream.getvalue())))['run_pd_under3_recorded'])
    def test_legacy_full_remains_compatible(self):
        stream=io.StringIO();writer=logger.TelemetryCsvWriter(stream,'FULL')
        self.assertTrue(writer.accept_header('#H,F,'+','.join(logger.FULL_FIELDS)))
        self.assertEqual(85,len(next(csv.reader(io.StringIO(stream.getvalue())))))

if __name__=='__main__':unittest.main()
