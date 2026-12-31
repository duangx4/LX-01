import hashlib
import io
import json
from pathlib import Path
import struct
import tempfile
import unittest
import zipfile
from contextlib import redirect_stderr, redirect_stdout

from raspberry_pi import __version__, bundle
from raspberry_pi.__main__ import main


def archive(files):
    output = io.BytesIO()
    with zipfile.ZipFile(output, 'w') as package:
        for name, payload in files.items():
            package.writestr(name, payload)
    return output.getvalue()


def digest(blob):
    return hashlib.sha256(blob).hexdigest()


def firmware():
    image = bytearray(1024)
    struct.pack_into('<III', image, 0, 0x20020000, 0x08000201, 0x08000211)
    struct.pack_into('<I', image, 4*15, 0x08000221)
    struct.pack_into('<I', image, 4*54, 0x08000231)
    return bytes(image)


class BundleTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.sources = {p.name: p.read_bytes() for p in Path(bundle.__file__).parent.glob('*.py')}
        self.metadata = f'lx01_pi-{__version__}.dist-info/METADATA'
        self.wheel = {f'raspberry_pi/{name}': data for name, data in self.sources.items()}
        self.wheel[self.metadata] = f'Name: lx01-pi\nVersion: {__version__}\n\n'.encode()
        self.images = {'lx01_chassis.bin': firmware(),
                       'lx01_chassis.hex': b'hex fixture', 'lx01_chassis.elf': b'elf fixture'}

    def build(self, *, wheel_name=bundle.WHEEL, manifest_override=None):
        wheel = archive(self.wheel)
        pi = archive({**self.sources, wheel_name: wheel})
        stm = archive(self.images)
        (self.root / bundle.STM).write_bytes(stm)
        (self.root / bundle.PI).write_bytes(pi)
        items = {bundle.PI: pi, bundle.STM: stm, **self.images, wheel_name: wheel}
        manifest = {name: digest(data) for name, data in items.items()}
        manifest.update(manifest_override or {})
        raw = json.dumps(manifest).encode()
        (self.root / 'SHA256.json').write_bytes(raw)
        return digest(raw)

    def test_manifest_pin_and_current_modules(self):
        pin = self.build()
        result = bundle.verify_bundle(self.root, pin.upper())
        self.assertTrue(result['ok'] and result['manifest_pinned'])
        self.assertEqual(result['manifest_sha256'], pin)
        self.assertEqual(result['modules'], len(self.sources))
        self.assertIsNone(result['firmware']['readback'])
        self.assertEqual(result['firmware']['usart2'], '0x08000231')
        self.assertFalse(bundle.verify_bundle(self.root)['manifest_pinned'])
        with self.assertRaisesRegex(ValueError, 'SHA256.json'):
            bundle.verify_bundle(self.root, '0'*64)

    def test_damaged_outer_archive_and_stale_inner_digests(self):
        self.build()
        (self.root / bundle.PI).write_bytes(b'not a zip')
        with self.assertRaisesRegex(ValueError, 'SHA-256 mismatch'):
            bundle.verify_bundle(self.root)
        for name in [*bundle.IMAGES, bundle.WHEEL]:
            with self.subTest(name=name), self.assertRaisesRegex(ValueError, 'SHA-256 mismatch'):
                self.build(manifest_override={name: '0'*64})
                bundle.verify_bundle(self.root)

    def test_repacked_wrong_version_and_old_modules(self):
        self.build(wheel_name='lx01_pi-0.2.1-py3-none-any.whl')
        with self.assertRaisesRegex(ValueError, 'manifest'):
            bundle.verify_bundle(self.root)
        self.sources['drive.py'] = b'not the same release'
        self.build()
        with self.assertRaisesRegex(ValueError, 'drive.py'):
            bundle.verify_bundle(self.root)
        self.wheel['raspberry_pi/drive.py'] = self.sources['drive.py']
        self.build()
        with self.assertRaisesRegex(ValueError, 'drive.py'):
            bundle.verify_bundle(self.root)

    def test_missing_module_bad_wheel_metadata_or_extra_image(self):
        self.images['vehicle_can_diag.bin'] = b'bench'
        self.build()
        with self.assertRaisesRegex(ValueError, 'manifest'):
            bundle.verify_bundle(self.root)
        del self.images['vehicle_can_diag.bin']
        del self.wheel['raspberry_pi/link_check.py']
        self.build()
        with self.assertRaisesRegex(ValueError, 'module list'):
            bundle.verify_bundle(self.root)
        self.wheel[self.metadata] = b'Name: lx01-pi\nVersion: 0.2.1\n'
        self.build()
        with self.assertRaisesRegex(ValueError, 'metadata'):
            bundle.verify_bundle(self.root)

    def test_repacked_bad_vectors_or_truncated_image(self):
        self.images['lx01_chassis.bin'] = firmware()[:216]
        self.build()
        with self.assertRaisesRegex(ValueError, 'image size'):
            bundle.verify_bundle(self.root)
        for slot, value in ((0, 0), (1, 0x08000200), (1, 0x08100001), (15, 0),
                            (54, 0x08000211), (54, 0x08000221), (54, 0x08000009)):
            image = bytearray(firmware())
            struct.pack_into('<I', image, slot*4, value)
            self.images['lx01_chassis.bin'] = bytes(image)
            self.build()
            with self.subTest(slot=slot, value=value), self.assertRaisesRegex(ValueError, 'F405'):
                bundle.verify_bundle(self.root)

    def test_flash_export_agrees_only_over_the_image_extent(self):
        pin = self.build()
        path = self.root / 'saved-flash.bin'
        for size in (len(firmware()), 16384, 1024*1024):
            blob = firmware() + bytes([0xff]) * (size-len(firmware()))
            path.write_bytes(blob)
            out = io.StringIO()
            with redirect_stdout(out):
                rc = main(['verify-bundle', str(self.root), '--manifest-sha256', pin, '--readback-bin', str(path)])
            self.assertEqual(rc, 0)
            self.assertEqual(json.loads(out.getvalue())['firmware']['readback'],
                             {'start': '0x08000000', 'matched_bytes': 1024,
                              'unchecked_tail_bytes': size-1024, 'file_sha256': digest(blob)})

    def test_flash_export_must_be_pinned_regular_complete_and_identical(self):
        pin = self.build()
        path = self.root / 'flash.bin'
        with self.assertRaisesRegex(ValueError, 'manifest-sha256'):
            bundle.verify_bundle(self.root, readback_bin=path)
        with self.assertRaisesRegex(ValueError, 'regular'):
            bundle.verify_bundle(self.root, pin, readback_bin=self.root)
        for blob in (b'', firmware()[:-1], bytes(1024*1024 + 1)):
            path.write_bytes(blob)
            with self.assertRaisesRegex(ValueError, 'readback bytes'):
                bundle.verify_bundle(self.root, pin, readback_bin=path)
        for i in (0, 512, 1023):
            blob = bytearray(firmware())
            blob[i] ^= 1
            path.write_bytes(blob)
            err = io.StringIO()
            with redirect_stderr(err):
                rc = main(['verify-bundle', str(self.root), '--manifest-sha256', pin, '--readback-bin', str(path)])
            self.assertEqual(rc, 2)
            self.assertIn(f'0x{0x08000000+i:08X}', err.getvalue())
            self.assertEqual(path.read_bytes(), blob)

    def test_malformed_manifest_or_archive_fails_closed(self):
        for data in (b'{}', b'[]', b'{"x":1,"x":2}', b'not json'):
            (self.root / 'SHA256.json').write_bytes(data)
            with self.assertRaises(ValueError):
                bundle.verify_bundle(self.root)
        self.build(manifest_override={bundle.STM: digest(b'not zip')})
        (self.root / bundle.STM).write_bytes(b'not zip')
        with self.assertRaisesRegex(ValueError, 'invalid LX01'):
            bundle.verify_bundle(self.root)
