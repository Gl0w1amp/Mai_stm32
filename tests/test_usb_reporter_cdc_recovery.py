"""Source-level pins of the CDC IN recovery sequence; no target hardware.

The sources are read through native_harness.source(), so FW_TEST_REV=<git rev>
checks that revision instead of the working tree. Reading the working tree
unconditionally made every negative control pass vacuously.
"""
import unittest

from native_harness import source

REPORTER = "Core/Src/usb_reporter.c"
CDC_IF = "Middlewares/Third_Party/AL94_USB_Composite/COMPOSITE/App/usbd_cdc_acm_if.c"


def c_function_body(text, signature):
    start = text.index(signature)
    opening_brace = text.index("{", start)
    depth = 0
    for index in range(opening_brace, len(text)):
        if text[index] == "{":
            depth += 1
        elif text[index] == "}":
            depth -= 1
            if depth == 0:
                return text[opening_brace + 1 : index]
    raise AssertionError(f"unterminated function: {signature}")


class UsbReporterCdcRecoverySourceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.reporter_source = source(REPORTER)
        cls.cdc_if_source = source(CDC_IF)

    def test_cdc_gate_and_watchdog_are_armed_before_submit(self):
        body = c_function_body(
            self.reporter_source,
            "static void usb_reporter_cdc_service_endpoint(void)",
        )
        submit = body.index("tx_result = CDC_Transmit(0u")

        self.assertLess(body.index("cdc_in_ready = 0u;"), submit)
        self.assertLess(body.index("cdc_in_watchdog_armed = 1u;"), submit)
        self.assertLess(body.index("cdc_in_flight_start_tick = now;"), submit)
        self.assertNotIn("cdc_in_ready = 0u;", body[submit:])

    def test_live_refresh_preserves_outstanding_retry_age(self):
        body = c_function_body(
            self.reporter_source,
            "static uint8_t usb_reporter_cdc_update_live_latest(",
        )

        self.assertNotIn("cdc_ep.enqueue_tick =", body)
        self.assertNotIn("cdc_ep.retry_count =", body)

    def test_cdc_abort_is_guarded_and_reports_failure(self):
        body = c_function_body(self.cdc_if_source, "uint8_t CDC_AbortTx(uint8_t ch)")
        take = body.index("UsbTxGuard_Take(0u)")
        flush = body.index("USBD_LL_FlushEP")
        reset = body.index("TxState = 0U")
        give = body.index("UsbTxGuard_Give()")

        self.assertLess(take, flush)
        self.assertLess(flush, reset)
        self.assertLess(reset, give)
        self.assertIn("return (uint8_t)USBD_BUSY;", body)

    def test_recovery_rearms_only_after_successful_abort(self):
        # Anchored on the name only: the recovery now also receives the caller's
        # snapshotted start tick, so the parameter list is not part of the intent.
        body = c_function_body(
            self.reporter_source,
            "static uint8_t usb_reporter_cdc_recover_in_stall(",
        )
        abort = body.index("CDC_AbortTx(0u)")
        early_return = body.index("return 0u;", abort)
        rearm = body.index("cdc_in_ready = 1u;")

        self.assertLess(abort, early_return)
        self.assertLess(early_return, rearm)
        # The latency must come from the snapshot, never from a second load of
        # the ISR-written tick (a racing completion stores 0 there).
        self.assertNotIn("now - cdc_in_flight_start_tick", body)


if __name__ == "__main__":
    unittest.main()
