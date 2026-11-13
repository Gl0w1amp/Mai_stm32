"""USB device stack as built: descriptors, endpoint/PMA layout, EP0 requests.

No target hardware. tests/native/usb_stack_test.c compiles the complete AL94
stack the firmware ships (usb_device.c, usbd_desc.c, core, composite class, the
five classes, the custom/vendor HID interfaces and Target/usbd_conf.c) as
separate translation units over a fake PCD HAL, boots it like main.c does and
talks to it like a host: bus reset, SET_ADDRESS, SET_CONFIGURATION, then
control requests through the real HAL_PCD_SetupStageCallback().

Layout: the descriptors a host reads are pinned byte for byte (goldens below),
because Hub, Affine_IO, SetCurva and the game's COM mapping all key on them.
The rules around them catch what AL94 does not check itself: endpoint numbers
beyond the eight EPnR registers (the HAL masks them to 3 bits, so 0x88 would
silently become EP0), directions sharing a register with different transfer
types, and PMA buffers that overlap, sit on the buffer table or leave the
1 KiB packet memory. Every goldened byte was read from this build before the
endpoint-request fix and is unchanged by it.

Endpoint requests: the composite class used to route every request by
LOBYTE(wIndex) as an interface number, so CLEAR_FEATURE(ENDPOINT_HALT) for the
CDC bulk OUT 0x02 reached interface 2 (vendor HID), which STALLed EP0 after the
core had already cleared the halt and queued the status stage. And the core
indexed its own and the HAL's endpoint arrays with whatever endpoint address a
host named: a standard request for an endpoint the device does not have
(0x0A, 0x12, 0x7F, ...) wrote past them. It is now a Request Error. The fake
HAL counts any endpoint number of 8 or more instead of masking it into range.
FW_TEST_REV=v1.6.2-beta.3 fails the five endpoint-request tests that expect
the fixes and the source check of the composite's endpoint branch; the
goldens and layout rules pass there.
"""
import re
import unittest

from native_harness import NativeBuilder, source, source_files

AL94 = "Middlewares/Third_Party/AL94_USB_Composite/COMPOSITE"
CLASSES = ("COMPOSITE", "CDC_ACM", "HID_KEYBOARD", "HID_CUSTOM", "HID_VENDOR", "HID_TOUCH")
SOURCES = (
    f"{AL94}/App/usb_device.c",
    f"{AL94}/App/usbd_desc.c",
    f"{AL94}/App/usbd_hid_custom_if.c",
    f"{AL94}/App/usbd_hid_vendor_if.c",
    f"{AL94}/Target/usbd_conf.c",
    f"{AL94}/Core/Src/usbd_core.c",
    f"{AL94}/Core/Src/usbd_ctlreq.c",
    f"{AL94}/Core/Src/usbd_ioreq.c",
    f"{AL94}/Class/COMPOSITE/Src/usbd_composite.c",
    f"{AL94}/Class/CDC_ACM/Src/usbd_cdc_acm.c",
    f"{AL94}/Class/HID_KEYBOARD/Src/usbd_hid_keyboard.c",
    f"{AL94}/Class/HID_CUSTOM/Src/usbd_hid_custom.c",
    f"{AL94}/Class/HID_VENDOR/Src/usbd_hid_vendor.c",
    f"{AL94}/Class/HID_TOUCH/Src/usbd_hid_touch.c",
)
INCLUDE_DIRS = (
    "Composite", "Core/Inc", f"{AL94}/App", f"{AL94}/Target", f"{AL94}/Core/Inc",
    *(f"{AL94}/Class/{name}/Inc" for name in CLASSES),
)
# Plain <stdint.h> headers the interfaces include; main.h and usb.h come from
# tests/native/usb_stack/ instead.
CORE_HEADERS = ("usb_reporter.h", "serial_protocol.h", "serial_commands.h", "byte_pack.h",
                "usb_sof_sync.h")

PMA_BYTES = 1024          # RM0440: 1 KiB USB packet memory on the G431
EP_TYPES = {0: "control", 1: "isochronous", 2: "bulk", 3: "interrupt"}

GOLDEN_CONFIG = bytes.fromhex("".join((
    "0902b600060100c032",   # configuration: 182 bytes, 6 interfaces, self-powered, 100 mA
    "090400000103010106",   # MI_00 keyboard (HID boot keyboard), iInterface 6
    "092111010001221700",   #   HID 1.11, report descriptor 23 bytes
    "070581030e0001",       #   0x81 IN interrupt 14 bytes, 1 ms
    "090401000103000007",   # MI_01 custom HID (buttons/touch bitmap), iInterface 7
    "092111010001221500",   #   report descriptor 21 bytes
    "07058203180001",       #   0x82 IN interrupt 24 bytes, 1 ms
    "090402000203000008",   # MI_02 vendor command HID, iInterface 8
    "092111010001221b00",   #   report descriptor 27 bytes
    "07058303400001",       #   0x83 IN interrupt 64 bytes, 1 ms
    "07050103400001",       #   0x01 OUT interrupt 64 bytes, 1 ms
    "080b030202020100",     # IAD: interfaces 3-4, CDC ACM
    "090403000102020109",   # MI_03 CDC communication, iInterface 9
    "0524001001",           #   header, CDC 1.10
    "0524010004",           #   call management, data interface 4
    "04240202",             #   ACM capabilities 0x02
    "0524060304",           #   union 3 -> 4
    "07058503080010",       #   0x85 IN interrupt 8 bytes, 16 ms (notification)
    "09040400020a000000",   # MI_04 CDC data
    "07050202100000",       #   0x02 OUT bulk 16 bytes
    "07058402400000",       #   0x84 IN bulk 64 bytes
    "09040500010300000a",   # MI_05 touch stream HID, iInterface 10
    "092111010001221700",   #   report descriptor 23 bytes
    "07058603400001",       #   0x86 IN interrupt 64 bytes, 1 ms
)))
# bcdUSB 2.00, IAD device class EF/02/01, EP0 64, VID AFF1, bcdDevice 2.01.
GOLDEN_DEVICE = {
    1: bytes.fromhex("12010002ef020140f1afa552010201020301"),  # PID 52A5
    2: bytes.fromhex("12010002ef020140f1afa652010201020301"),  # PID 52A6
}
GOLDEN_STRINGS = {
    0: bytes.fromhex("04030904"),  # LANGID 0x0409
    1: "AffineLab",
    2: {1: "Curva Controller 1P", 2: "Curva Controller 2P"},
    # UID word0 + word2 as 8 hex digits, then the top 4 hex digits of word1,
    # from the fixture's fake UID (the Hub identifies boards by this string).
    3: "206B38913338",
    4: "CDC Config",
    5: "CDC Interface",
    6: "Curva USB KeyBoard",
    7: "Curva Mai Input",
    8: "Curva Mai Command",
    9: "STM32 CDC ACM0",
    10: "Curva Mai Touch Stream",
    0xEE: bytes.fromhex("12034d005300460054003100300030002100"),  # MSFT100, vendor code 0x21
}
GOLDEN_REPORTS = {
    0: bytes.fromhex("05010906a1010507190029dd150025017508950e8100c0"),
    1: bytes.fromhex("06caff0901a101150026ff007508951809018102c0"),
    2: bytes.fromhex("06caff0902a101150026ff007508954009018102954009019102c0"),
    3: None,  # CDC interfaces have no report descriptor: STALL
    4: None,
    5: bytes.fromhex("0600ff0931a1018531150026ff007508953f09018102c0"),
}
# Vendor request 0x21, wIndex 6: 16-byte container ID from the fake UID + PID + VID.
GOLDEN_CONTAINER_ID = {
    1: bytes.fromhex("1800000000010600410035000451384390383620a552f1af"),
    2: bytes.fromhex("1800000000010600410035000451384390383620a652f1af"),
}
# The one endpoint number whose two directions differ in type. The STM32 USB
# block has one EPnR (one EP_TYPE) per number; composite Init opens the CDC
# first, so EP2R ends up interrupt and the bulk OUT runs on it. Both are
# handshaked non-isochronous types and released firmware already runs this
# way; any other mix is new and must be looked at, not added here.
ALLOWED_TYPE_MIX = {2: ("interrupt", "bulk")}


def headers():
    found = ["Composite/AL94.I-CUBE-USBD-COMPOSITE_conf.h"]
    found += [f"Core/Inc/{name}" for name in CORE_HEADERS]
    for directory in INCLUDE_DIRS[2:]:
        found += source_files(directory, ".h")
    return tuple(found)


def string_descriptor(value):
    if isinstance(value, bytes):
        return value
    encoded = value.encode("utf-16-le")
    return bytes((2 + len(encoded), 3)) + encoded


def descriptors(blob):
    items, offset = [], 0
    while offset < len(blob):
        length = blob[offset]
        if length < 2:
            raise AssertionError(f"descriptor of length {length} at offset {offset}")
        items.append(blob[offset:offset + length])
        offset += length
    return items


def endpoints(config):
    """(address, type name, wMaxPacketSize) of every endpoint descriptor."""
    return [(d[2], EP_TYPES[d[3] & 3], d[4] | (d[5] << 8)) for d in descriptors(config) if d[1] == 5]


def pma_bytes(address, max_packet):
    # An OUT buffer is sized by COUNTn_RX: 2-byte blocks up to 62 bytes, 32-byte
    # blocks above (PCD_SET_EP_CNT_RX_REG); the peripheral may write all of it.
    if address & 0x80:
        return max_packet
    block = 2 if max_packet <= 62 else 32
    return -(-max_packet // block) * block


def define_value(path, name):
    return int(re.search(rf"#define\s+{name}\s+(0x[0-9A-Fa-f]+|\d+)U?", source(path)).group(1), 0)


class UsbStack:
    builder = None
    dumps = {}

    @classmethod
    def exe(cls):
        return cls.builder.build_tree("usb_stack", "usb_stack_test.c", SOURCES, headers(), INCLUDE_DIRS)

    @classmethod
    def run(cls, case):
        return cls.builder.run(cls.exe(), case)

    @classmethod
    def dump(cls, role):
        if role not in cls.dumps:
            proc = cls.run(role - 1)
            if proc.returncode:
                raise AssertionError(proc.stdout + proc.stderr)
            dump = {"pma": [], "open": [], "strings": {}, "reports": {}}
            for line in proc.stdout.splitlines():
                tag, *fields = line.split()
                if tag == "PMA":
                    dump["pma"].append((int(fields[0], 16), int(fields[1]), int(fields[2])))
                elif tag == "OPEN":
                    dump["open"].append((int(fields[0], 16), EP_TYPES[int(fields[1])], int(fields[2])))
                elif tag in ("DEV", "CFG", "CID", "STR", "RPT"):
                    data = None if fields[1] == "STALL" else bytes.fromhex(fields[1])
                    if tag == "STR":
                        dump["strings"][int(fields[0])] = data
                    elif tag == "RPT":
                        dump["reports"][int(fields[0])] = data
                    else:
                        dump[tag] = data
            cls.dumps[role] = dump
        return cls.dumps[role]


def setUpModule():
    UsbStack.builder = NativeBuilder(prefix="mai-usb-stack-")


def tearDownModule():
    UsbStack.builder.cleanup()


class UsbDescriptorGoldenTests(unittest.TestCase):
    def test_configuration_descriptor_is_byte_identical(self):
        for role in (1, 2):
            with self.subTest(role=role):
                self.assertEqual(UsbStack.dump(role)["CFG"].hex(), GOLDEN_CONFIG.hex())

    def test_device_descriptor_is_byte_identical(self):
        for role in (1, 2):
            with self.subTest(role=role):
                device = UsbStack.dump(role)["DEV"]
                self.assertEqual(device.hex(), GOLDEN_DEVICE[role].hex())
                self.assertEqual(int.from_bytes(device[8:10], "little"), 0xAFF1)
                self.assertEqual(int.from_bytes(device[10:12], "little"), {1: 0x52A5, 2: 0x52A6}[role])
                self.assertEqual(int.from_bytes(device[12:14], "little"), 0x0201)

    def test_strings_are_unchanged(self):
        for role in (1, 2):
            strings = UsbStack.dump(role)["strings"]
            self.assertEqual(sorted(strings), sorted(GOLDEN_STRINGS))
            for index, golden in GOLDEN_STRINGS.items():
                golden = golden[role] if isinstance(golden, dict) else golden
                with self.subTest(role=role, index=index):
                    self.assertEqual(strings[index], string_descriptor(golden))

    def test_report_descriptors_are_unchanged(self):
        reports = UsbStack.dump(1)["reports"]
        self.assertEqual(reports, GOLDEN_REPORTS)
        # The HID descriptors in the configuration announce the same lengths.
        hid = [d for d in descriptors(GOLDEN_CONFIG) if d[1] == 0x21]
        self.assertEqual([d[7] | (d[8] << 8) for d in hid],
                         [len(r) for r in reports.values() if r is not None])

    def test_container_id_is_unchanged(self):
        for role in (1, 2):
            with self.subTest(role=role):
                self.assertEqual(UsbStack.dump(role)["CID"].hex(), GOLDEN_CONTAINER_ID[role].hex())


class UsbLayoutRuleTests(unittest.TestCase):
    """Rules that hold for any layout, checked on the real build."""

    @classmethod
    def setUpClass(cls):
        cls.dump = UsbStack.dump(1)
        cls.config = cls.dump["CFG"]
        cls.endpoints = endpoints(cls.config)
        usb_c = source("Core/Src/usb.c")
        cls.registers = int(re.search(r"hpcd_USB_FS\.Init\.dev_endpoints = (\d+);", usb_c).group(1))
        ll_usb = "Drivers/STM32G4xx_HAL_Driver/Inc/stm32g4xx_ll_usb.h"
        cls.ep_addr_mask = define_value(ll_usb, "EP_ADDR_MSK")
        cls.btable = define_value(ll_usb, "BTABLE_ADDRESS")

    def test_total_length_and_interface_count(self):
        self.assertEqual(int.from_bytes(self.config[2:4], "little"), len(self.config))
        interfaces = sorted({d[2] for d in descriptors(self.config) if d[1] == 4})
        self.assertEqual(interfaces, list(range(len(interfaces))))
        self.assertEqual(self.config[4], len(interfaces))

    def test_endpoint_numbers_fit_the_endpoint_registers(self):
        # dev_endpoints = 8 registers, EP0 included; the HAL indexes them with
        # EP_ADDR_MSK, so a number of 8 or more aliases a lower endpoint.
        self.assertEqual(self.ep_addr_mask, self.registers - 1)
        for address, _, _ in self.endpoints:
            with self.subTest(endpoint=f"0x{address:02X}"):
                self.assertEqual(address & 0x70, 0)
                self.assertTrue(1 <= (address & 0x0F) <= self.ep_addr_mask)
        addresses = [address for address, _, _ in self.endpoints]
        self.assertEqual(len(addresses), len(set(addresses)), "endpoint address used twice")

    def test_only_ep2_mixes_transfer_types(self):
        by_number = {}
        for address, kind, _ in self.endpoints:
            by_number.setdefault(address & 0x0F, {})["in" if address & 0x80 else "out"] = kind
        mixed = {number: (kinds["in"], kinds["out"]) for number, kinds in by_number.items()
                 if len(kinds) == 2 and kinds["in"] != kinds["out"]}
        self.assertEqual(mixed, ALLOWED_TYPE_MIX)

    def test_opened_endpoints_match_the_descriptor(self):
        opened = sorted(self.dump["open"])
        self.assertEqual(opened, sorted([(0x00, "control", 64), (0x80, "control", 64), *self.endpoints]))

    def test_pma_buffers_fit_without_overlap(self):
        sizes = {address: mps for address, _, mps in self.dump["open"]}
        configured = [address for address, _, _ in self.dump["pma"]]
        self.assertEqual(len(configured), len(set(configured)), "endpoint given two PMA buffers")
        # An opened endpoint without a PMAConfig() would keep address 0, i.e.
        # the buffer table.
        self.assertEqual(sorted(configured), sorted(sizes))
        spans = []
        for address, kind, start in self.dump["pma"]:
            with self.subTest(endpoint=f"0x{address:02X}"):
                self.assertEqual(kind, 0, "double buffering needs two buffers")
                self.assertEqual(start % 2, 0, "PMA buffers are half-word aligned")
                spans.append((start, start + pma_bytes(address, sizes[address]), f"0x{address:02X}"))
        # Buffer table: one 8-byte entry per endpoint register.
        spans.append((self.btable, self.btable + 8 * self.registers, "BTABLE"))
        spans.sort()
        for (_, end, first), (start, _, second) in zip(spans, spans[1:]):
            self.assertLessEqual(end, start, f"{first} overlaps {second}")
        self.assertLessEqual(max(end for _, end, _ in spans), PMA_BYTES)

    def test_endpoint_table_in_docs_matches_the_descriptor(self):
        rows = re.findall(r"^\| `0x([0-9A-Fa-f]{2})` \| (IN|OUT) \| [^|]+\| (Interrupt|Bulk) \|",
                          source("docs/usb-endpoints.md"), flags=re.MULTILINE)
        documented = sorted((int(address, 16), direction, kind.lower()) for address, direction, kind in rows)
        actual = sorted((address, "IN" if address & 0x80 else "OUT", kind)
                        for address, kind, _ in self.endpoints)
        self.assertEqual(documented, actual)


class UsbEndpointRequestTests(unittest.TestCase):
    def run_case(self, case):
        proc = UsbStack.run(case)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    def test_clear_halt_completes_on_every_endpoint(self):
        # Fails on v1.6.2-beta.3 for 0x02: status ZLP queued, then EP0 STALLed.
        self.run_case(2)

    def test_halt_set_by_the_host_is_cleared_on_the_cdc_bulk_out(self):
        self.run_case(3)

    def test_class_and_vendor_requests_to_an_endpoint_stall(self):
        # On v1.6.2-beta.3 such a request went unanswered or reached whichever
        # interface had the endpoint's number.
        self.run_case(4)

    def test_interface_requests_keep_their_routing(self):
        self.run_case(5)

    def test_requests_for_missing_endpoints_are_request_errors_when_configured(self):
        # Fails on v1.6.2-beta.3: SET_FEATURE(HALT) on 0x0A reaches the HAL as
        # endpoint 10 (OUT_ep[10], past the array, halting the CDC bulk OUT),
        # GET_STATUS on 0x12 answers 2 bytes read from past ep_out[16].
        self.run_case(6)

    def test_requests_for_missing_endpoints_are_request_errors_when_addressed(self):
        # Fails on v1.6.2-beta.3: the addressed-state branch STALLs the named
        # endpoint itself (0x0A: OUT_ep[10] again) and only EP0 IN.
        self.run_case(7)

    def test_cdc_class_out_data_stage_is_bounded(self):
        # Fails on v1.7.1: a class OUT request to the CDC interface armed EP0
        # with the host's wLength into the 512-byte hcdc->data[], so wLength
        # 576 or 0xFFFF was received past it.
        self.run_case(8)

    def test_no_class_acts_on_an_endpoint_request(self):
        # The composite answers endpoint-recipient requests itself and never
        # hands them to a class (usbd_composite.c). That is only right while no
        # class does anything on a halt clear or defines a request for one of
        # its endpoints; a class that starts to must be routed to instead.
        for name in CLASSES[1:]:
            text = "\n".join(source(path) for path in SOURCES if f"/Class/{name}/" in path)
            with self.subTest(cls=name):
                self.assertTrue(text)
                self.assertEqual(set(re.findall(r"case USB_REQ_CLEAR_FEATURE:\s*(\S+)", text)) - {"break;"},
                                 set())
                self.assertNotIn("USB_REQ_RECIPIENT_ENDPOINT", text)
        composite = source(f"{AL94}/Class/COMPOSITE/Src/usbd_composite.c")
        self.assertRegex(composite, r"== USB_REQ_RECIPIENT_ENDPOINT\)\s*\{\s*if \(\(req->bmRequest & "
                                    r"USB_REQ_TYPE_MASK\) == USB_REQ_TYPE_STANDARD\)\s*\{\s*return \(uint8_t\)USBD_OK;")


if __name__ == "__main__":
    unittest.main()
