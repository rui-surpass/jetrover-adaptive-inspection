from pathlib import Path
import queue
import struct
import tempfile
import threading
import unittest
from inspection.feedback_reliability import BoundedReadMixin,read_lock,ReadBusy


class Board(BoundedReadMixin):
    inspection_packet_timeout_s=.01
    def __init__(self,reply):
        self.reply=reply;self.writes=[]
        self.servo_read_lock=threading.Lock();self.bus_servo_queue=queue.Queue()
    def buf_write(self,function,data):
        self.writes.append((function,data))
        if self.reply is not None:self.bus_servo_queue.put(self.reply)


class ReliabilityTests(unittest.TestCase):
    def test_valid_reply_matches_id_and_command(self):
        board=Board(struct.pack('<BBbh',2,5,0,765))
        self.assertEqual(board.bus_servo_read_and_unpack(2,5,'<BBbh'),[765])
        self.assertEqual(board.writes,[(5,[5,2])])
        self.assertFalse(getattr(board,'inspection_read_fault',None))

    def test_missing_reply_is_bounded_and_late_reply_cannot_be_reused(self):
        board=Board(None)
        self.assertIsNone(board.bus_servo_read_and_unpack(2,5,'<BBbh'))
        self.assertIn('reply_timeout',board.inspection_read_fault)
        board.bus_servo_queue.put(struct.pack('<BBbh',2,5,0,765))
        self.assertIsNone(board.bus_servo_read_and_unpack(2,5,'<BBbh'))
        self.assertEqual(len(board.writes),1)
        self.assertFalse(board.servo_read_lock.locked())

    def test_wrong_reply_never_becomes_measured_position(self):
        for reply in (b'x',struct.pack('<BBbh',3,5,0,765),struct.pack('<BBbh',2,6,0,765),struct.pack('<BBbh',2,5,-1,765)):
            board=Board(reply)
            self.assertIsNone(board.bus_servo_read_and_unpack(2,5,'<BBbh'))
            self.assertTrue(board.inspection_read_fault)
        board=Board(struct.pack('<BBbB',4,18,-1,4))
        self.assertIsNone(board.bus_servo_read_and_unpack(4,18,'<BBbB'))
        self.assertIn('received_id=4, received_cmd=18, status=-1',board.inspection_read_fault)

    def test_pending_reply_does_not_trigger_another_serial_request(self):
        board=Board(None);board.bus_servo_queue.put(b'old')
        self.assertIsNone(board.bus_servo_read_and_unpack(2,5,'<BBbh'))
        self.assertFalse(board.writes)

    def test_verified_id_reuse_does_not_skip_live_position_validation(self):
        board=Board(struct.pack('<BBbB',4,18,0,4))
        self.assertEqual(board.bus_servo_read_and_unpack(4,18,'<BBbB'),[4])
        self.assertEqual(board.bus_servo_read_and_unpack(4,18,'<BBbB'),[4])
        self.assertEqual(board.writes,[(5,[18,4])])
        board.reply=struct.pack('<BBbh',3,5,0,500)
        self.assertIsNone(board.bus_servo_read_and_unpack(4,5,'<BBbh'))
        self.assertIn('received_id=3',board.inspection_read_fault)

    def test_cross_client_read_lock_releases_and_cancellation_works(self):
        with tempfile.TemporaryDirectory() as temp:
            path=Path(temp)/'servo_read.lock'
            with read_lock(path,timeout=0):
                with self.assertRaises(ReadBusy):
                    with read_lock(path,timeout=0):pass
            with read_lock(path,timeout=0):pass
            def cancel():raise InterruptedError('cancelled')
            with self.assertRaises(InterruptedError):
                with read_lock(path,check_cancel=cancel):pass


if __name__=='__main__':unittest.main()
