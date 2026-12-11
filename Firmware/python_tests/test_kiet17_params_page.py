import importlib.util
from pathlib import Path
import struct
import tempfile
import unittest
import zlib
spec=importlib.util.spec_from_file_location('kiet17_params',Path(__file__).resolve().parents[1]/'tools/params_page.py')
validator=importlib.util.module_from_spec(spec);spec.loader.exec_module(validator)


class ParameterPages(unittest.TestCase):
    def record(self,magic=0x4B313731,version=9,size=228):
        data=bytearray(b'\xff'*1024)
        data[:size]=b'\0'*size
        struct.pack_into('<IHH',data,0,magic,version,size)
        struct.pack_into('<I',data,size-4,zlib.crc32(data[:size-4])&0xffffffff)
        return data

    def inspect(self,data):
        with tempfile.TemporaryDirectory() as root:
            p=Path(root)/'params.bin';p.write_bytes(data);return validator.inspect(p)

    def test_only_kiet17_crc_record_is_restorable(self):
        self.assertTrue(self.inspect(self.record())['valid'])
        self.assertFalse(self.inspect(self.record(0x41475631,8,220))['valid'])
        self.assertFalse(self.inspect(self.record(0x41475632,1,228))['valid'])
        self.assertFalse(self.inspect(self.record(size=224))['valid'])

    def test_corrupted_or_partial_backup_is_rejected(self):
        data=self.record();data[100]^=1
        self.assertFalse(self.inspect(data)['valid'])
        with self.assertRaises(ValueError):self.inspect(data[:512])


if __name__=='__main__':unittest.main()
