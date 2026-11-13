"""Source-level pin of the 64-bit benchmark cycle counter; no target hardware.

benchmark_cycles64() extends DWT->CYCCNT to 64 bits with a shared "last value"
and a high word. Command_Task and Touch_Task both call it. The counter must be
read inside the critical section that updates that state: read before it, a
preempted caller compares an old value against a newer one another task
stored and counts a wrap that never happened (+2^32 cycles).

FW_TEST_REV=<rev> checks that revision; FW_TEST_REV=da214eb (v1.7.1) fails.
"""
import unittest

from native_harness import source
from test_usb_reporter_cdc_recovery import c_function_body

BENCHMARK = "Core/Src/benchmark.c"


class BenchmarkCycles64SourceTests(unittest.TestCase):
    def test_counter_is_read_inside_the_critical_section(self):
        body = c_function_body(source(BENCHMARK), "uint64_t benchmark_cycles64(void)")
        enter = body.index("taskENTER_CRITICAL();")
        leave = body.index("taskEXIT_CRITICAL();")
        read = body.index("benchmark_cycles()")
        self.assertEqual(body.count("benchmark_cycles()"), 1)
        self.assertLess(enter, read)
        self.assertLess(read, leave)


if __name__ == "__main__":
    unittest.main()
