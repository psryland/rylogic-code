"""Exercise the packaged p3d CLI using authored bytes only. Run from the repository root."""
import base64
import json
import math
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import unittest
import uuid
import zlib


def png(width, height, samples, channels=4):
    """Make an 8-bit, unprofiled PNG with no palette or row filters."""
    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data))
    stride = width * channels
    raw = b"".join(b"\0" + samples[y:y+stride] for y in range(0, len(samples), stride))
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">2I5B", width, height, 8, {1: 0, 4: 6}[channels], 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))


def dds(width, height, levels, fmt):
    """Make a tight uncompressed DX10 DDS, preserving the caller's independent levels."""
    header = [124, 0x2100f, height, width, width * (1 if fmt == 61 else 4), 0, len(levels)] + [0]*11
    header += [32, 4, int.from_bytes(b"DX10", "little"), 0, 0, 0, 0, 0, 0x401008, 0, 0, 0, 0]
    return b"DDS " + struct.pack("<36I", *header, fmt, 3, 0, 1, 0) + b"".join(levels)


def layout(data):
    """Return GPU format, mip count and the tightly packed DX10 payload."""
    assert data.startswith(b"DDS ") and data[84:88] == b"DX10"
    return struct.unpack_from("<I", data, 128)[0], max(1, struct.unpack_from("<I", data, 28)[0]), data[148:]


class CookTests(unittest.TestCase):
    """Black-box tests, independent of the P3D encoder and decoder implementations."""
    def setUp(self):
        self.root = Path.cwd()
        self.work = self.root / "obj" / ("p3d-texture-test-" + uuid.uuid4().hex)
        self.work.mkdir(parents=True)
        # Inspect and clean the fixture even on Windows hosts with legacy path limits.
        absolute = str(self.work)
        self.verbatim_work = Path("\\\\?\\UNC\\" + absolute[2:] if absolute.startswith("\\\\") else "\\\\?\\" + absolute)
        self.addCleanup(shutil.rmtree, self.verbatim_work)
        self.tool = Path(os.environ.get("TEST_P3D_EXE", self.root / "projects/tools/p3d/obj/x64/Debug/p3d.exe"))
        self.env = {**os.environ, "OMP_NUM_THREADS": "2", "P3D_PACK_LINEAR_MAPS": "0", "P3D_COMPRESS_MATERIAL_MAPS": "0"}
        if "TEST_P3D_EXE" not in self.env:
            self.env["PATH"] = str(self.root / "lib/x64/Debug") + os.pathsep + self.env["PATH"]
        self.env.pop("P3D_TEXTURE_CACHE", None)

    def run_tool(self, *args):
        result = subprocess.run([self.tool, *args], cwd=self.work, env=self.env, capture_output=True, timeout=30)
        self.assertEqual(result.returncode, 0, (result.stdout, result.stderr))

    def test_hierarchy_transforms_and_flat_exports(self):
        """Preserve child-local geometry while applying repeated transforms in model space."""
        self.check_hierarchy_transforms_and_flat_exports(1, (-2 / 3, 1 / 3, 2 / 3))

    def test_singular_and_reflected_hierarchy_flat_exports(self):
        """Export valid flattened and mirrored parents without inverting their transforms."""
        for z_scale, expected_normal in ((0, (0, 0, 1)), (-1, (-2 / 3, 1 / 3, -2 / 3))):
            with self.subTest(z_scale=z_scale):
                self.check_hierarchy_transforms_and_flat_exports(z_scale, expected_normal)

    def test_scaled_hierarchy_flat_export_normals(self):
        """Retain normal directions when small model units shrink the cofactor below the zero cutoff."""
        for scale in (0.001, 0.000001):
            for z_scale, expected_normal in ((1, (-2 / 3, 1 / 3, 2 / 3)), (0, (0, 0, 1)), (-1, (-2 / 3, 1 / 3, -2 / 3))):
                with self.subTest(scale=scale, z_scale=z_scale):
                    self.check_hierarchy_transforms_and_flat_exports(z_scale, expected_normal, scale)

    def test_reflected_flat_export_winding_and_nugget_ranges(self):
        """Keep triangle faces aligned with normals and preserve strip topology and adjacent nugget ranges."""
        # Independent P3D bytes retain both odd and even strips, which the glTF importer converts to lists.
        def chunk(chunk_id, payload):
            """Wrap an aligned P3D payload in its chunk header."""
            # Chunk lengths include their header and trailing four-byte alignment.
            payload += bytes(-len(payload) % 4)
            return struct.pack("<II", chunk_id, len(payload) + 8) + payload

        positions = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0), (0, 2, 0)]
        nuggets = [(4, [0, 1, 2, 2, 1, 3]), (5, [0, 1, 2, 3]), (5, [0, 1, 2, 3, 4]), (2, [0, 1])]
        geometry = chunk(0x3300, struct.pack("<IHH15f", 5, 0, 12, *(v for p in positions for v in p)))
        geometry += chunk(0x3310, struct.pack("<IHH15f", 5, 0, 12, *([0, 0, 1] * 5)))
        for topology, indices in nuggets:
            # Each nugget owns a tight 16-bit index buffer and declares positions plus normals.
            geometry += chunk(0x4000, struct.pack("<HH", topology, 5) + chunk(
                0x4010, struct.pack("<IHH", len(indices), 2, 2) + struct.pack(f"<{len(indices)}H", *indices)))

        for x_scale in (1, -1):
            # Reflection is inherited from an empty parent, leaving the binary child's geometry unchanged.
            transform = [x_scale, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
            child = chunk(0x3100, geometry)
            parent = chunk(0x3100, chunk(0x3103, struct.pack("<16f", *transform)) + child)
            source = chunk(0x44335250, chunk(0x100, struct.pack("<I", 0x10101)) + chunk(0x1000, chunk(0x3000, parent)))
            (self.work / "winding.p3d").write_bytes(source)
            (self.work / "winding.ldrscript").write_text(
                '*fi {"winding.p3d"} *fo {"winding.cpp" *Code} *fo {"winding.ldr" *Ldr} *fo {"unchanged.p3d"}')
            self.run_tool("winding.ldrscript")

            # Verify exact emitted indices, topology, and ranges, not merely the presence of a reflection branch.
            expected = [indices for _, indices in nuggets]
            if x_scale < 0:
                # A duplicate strip head reverses every real triangle's parity without reversing its traversal.
                expected = [[0, 2, 1, 2, 3, 1], [0, 0, 1, 2, 3], [0, 0, 1, 2, 3, 4], [0, 1]]
            cpp = (self.work / "winding.cpp").read_text()
            ldr = (self.work / "winding.ldr").read_text()
            index_body = re.search(r"#pragma region Indices\n(.*?)#pragma endregion", cpp, re.S).group(1)
            cpp_indices = [list(map(int, re.findall(r"\d+", body))) for body in
                           re.findall(r"// nugget \d+\n(.*?)(?=// nugget|};)", index_body, re.S)]
            ldr_indices = [(topology, list(map(int, re.findall(r"\d+", body)))) for topology, body in
                           re.findall(r"\*(TriList|TriStrip|LineList) \{(.*?)\}", ldr, re.S)]
            with self.subTest(x_scale=x_scale):
                # The unreflected control also proves line indices and following nugget boundaries stay unchanged.
                self.assertEqual(cpp_indices, expected)
                self.assertEqual(ldr_indices, list(zip(["TriList", "TriStrip", "TriStrip", "LineList"], expected)))
                ranges = [tuple(map(int, values)) for values in re.findall(
                    r"rdr::ETopo\{(\d+)\}.*?rdr::Range\{\d+,\d+\}, rdr::Range\{(\d+),(\d+)\}", cpp)]
                offset = 0
                expected_ranges = []
                for (topology, _), indices in zip(nuggets, expected):
                    # The next nugget starts after all emitted indices, including the strip's degenerate head.
                    expected_ranges.append((topology, offset, offset + len(indices)))
                    offset += len(indices)
                self.assertEqual(ranges, expected_ranges)

            # A second export of the unchanged binary must reproduce the flat geometry exactly.
            (self.work / "roundtrip.ldrscript").write_text(
                '*fi {"unchanged.p3d"} *fo {"roundtrip.cpp" *Code} *fo {"roundtrip.ldr" *Ldr}')
            self.run_tool("roundtrip.ldrscript")
            self.assertEqual((self.work / "roundtrip.cpp").read_text(), cpp)
            self.assertEqual((self.work / "roundtrip.ldr").read_text(), ldr)

    def check_hierarchy_transforms_and_flat_exports(self, z_scale, expected_normal, scale=1):
        """Check model-space exports and unchanged binary-local geometry for the supplied parent scale."""
        # A rotated, scaled parent distinguishes model-space translation from child-local rebaking.
        positions = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]
        normals = [(1 / math.sqrt(3), 1 / math.sqrt(3), 1 / math.sqrt(3))] * 3
        data = struct.pack("<18f", *(value for vector in positions + normals for value in vector))
        scene = {
            "asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}],
            "nodes": [
                {"mesh": 0, "rotation": [0, 0, math.sqrt(0.5), math.sqrt(0.5)], "scale": [2 * scale, scale, z_scale * scale], "children": [1]},
                {"mesh": 1, "translation": [2, 0, 0]},
            ],
            "buffers": [{"uri": "data:application/octet-stream;base64," + base64.b64encode(data).decode(), "byteLength": len(data)}],
            "bufferViews": [{"buffer": 0, "byteLength": 36}, {"buffer": 0, "byteOffset": 36, "byteLength": 36}],
            "accessors": [
                {"bufferView": index, "componentType": 5126, "count": 3, "type": "VEC3"} for index in range(2)
            ],
            "meshes": [
                {"name": name, "primitives": [{"attributes": {"POSITION": 0, "NORMAL": 1}}]} for name in ("parent", "child")
            ],
        }
        (self.work / "hierarchy.gltf").write_text(json.dumps(scene))
        (self.work / "transform.ldr").write_text(
            '*fi {"hierarchy.gltf"} *fo {"before.p3d"} '
            '*Transform {*pos{5 0 0}} *Transform {*pos{0 7 0}} '
            '*fo {"after.p3d"} *fo {"after.cpp" *Code} *fo {"after.ldr" *Ldr}')
        self.run_tool("transform.ldr")

        def chunks(payload):
            """Read independently authored chunk headers without decoding vertex data."""
            offset = 0
            while offset != len(payload):
                chunk_id, length = struct.unpack_from("<II", payload, offset)
                self.assertGreaterEqual(length, 8)
                self.assertLessEqual(offset + length, len(payload))
                yield chunk_id, payload[offset + 8:offset + length]
                offset += length

        def root_mesh(payload):
            """Find the root mesh through the file, scene and mesh-list containers."""
            for chunk_id in (0x44335250, 0x1000, 0x3000, 0x3100):
                payload = dict(chunks(payload))[chunk_id]
            return dict(chunks(payload))

        # Binary output retains local vertices, normals, bounds, and child transforms; only the root placement changes.
        before = root_mesh((self.work / "before.p3d").read_bytes())
        after = root_mesh((self.work / "after.p3d").read_bytes())
        self.assertEqual(before.keys(), after.keys())
        for chunk_id in before.keys() - {0x3103}:
            self.assertEqual(before[chunk_id], after[chunk_id], hex(chunk_id))
        root_transform = struct.unpack("<16f", after[0x3103])
        self.assertEqual(root_transform[12:15], (5, 7, 0))
        self.assertIn(0x3103, dict(chunks(after[0x3100])))

        # Both flat formats must contain the same model-space geometry, including the inverse-transpose normal and tight bounds.
        expected_positions = [(5, 7, 0), (5, 9, 0), (4, 7, 0), (5, 11, 0), (5, 13, 0), (4, 11, 0)]
        expected_positions = [(5 + (x - 5) * scale, 7 + (y - 7) * scale, z * scale) for x, y, z in expected_positions]
        expected_normals = [expected_normal] * 6
        number = r"[-+]?\d+\.\d+"
        cpp = (self.work / "after.cpp").read_text()
        ldr = (self.work / "after.ldr").read_text()
        cpp_vectors = lambda section: [
            tuple(float(value) for value in vector)
            for body in re.findall(r"#pragma region " + section + r"\n(.*?)#pragma endregion", cpp, re.S)
            for vector in re.findall(r"\{(" + number + r")f, (" + number + r")f, (" + number + r")f, [01]\.0f\}", body)
        ]
        cpp_verts = cpp_vectors("Verts")
        for actual, expected in (
            (cpp_verts[::2], expected_positions), (cpp_verts[1::2], expected_normals),
            (cpp_vectors("BoundingBox"), [(5 - 0.5 * scale, 7 + scale, 0), (0.5 * scale, scale, 0), (5 - 0.5 * scale, 7 + 5 * scale, 0), (0.5 * scale, scale, 0)]),
            ([tuple(map(float, line.split())) for body in re.findall(r"\*Verts \{(.*?)\}", ldr, re.S) for line in body.splitlines() if line.strip()],
             expected_positions),
            ([tuple(map(float, line.split())) for body in re.findall(r"\*Normals \{(.*?)\}", ldr, re.S) for line in body.splitlines() if line.strip()],
             expected_normals),
        ):
            self.assertEqual(len(actual), len(expected))
            for actual_vector, expected_vector in zip(actual, expected):
                for actual_value, expected_value in zip(actual_vector, expected_vector):
                    self.assertAlmostEqual(actual_value, expected_value, places=5)

        # Reopening the binary hierarchy must reproduce both flat outputs without applying the model transform twice.
        (self.work / "roundtrip.ldrscript").write_text('*fi {"after.p3d"} *fo {"roundtrip.cpp" *Code} *fo {"roundtrip.ldr" *Ldr}')
        self.run_tool("roundtrip.ldrscript")
        for extension in ("cpp", "ldr"):
            self.assertEqual((self.work / f"after.{extension}").read_text(), (self.work / f"roundtrip.{extension}").read_text())

    def test_role_mips_and_roughness(self):
        # A non-block-sized base forces a lossless chain, exposing the actual filtering and sampled lane choices.
        original = bytes([0, 255, 0, 12, 0, 255, 0, 12, 255, 0, 255, 240, 255, 0, 255, 240])
        (self.work / "input.png").write_bytes(png(2, 2, original))
        (self.work / "rough.png").write_bytes(png(2, 2, bytes([0, 255, 128, 2]), 1))
        for role, fmt, args in [("mask", 61, []), ("normal", 28, []), ("colour", 29, ["rough.png"])]:
            self.run_tool("-CookTexture", role, "input.png", "out.dds", *args)
            actual_fmt, mips, body = layout((self.work / "out.dds").read_bytes())
            self.assertEqual((actual_fmt, mips), (fmt, 2))
            if role == "mask":
                self.assertEqual(body[:4], original[::4])
                self.assertLessEqual(abs(body[-1] - 128), 1)
            elif role == "normal":
                self.assertEqual(body[:16], original)
                self.assertTrue(all(abs(c - 128) <= 1 for c in body[-4:-1]), body[-4:])
            else:
                self.assertEqual(body[3:16:4], bytes([0, 255, 128, 2]))
                self.assertTrue(all(abs(c - 188) <= 1 for c in body[-4:-1]), body[-4:])
                self.assertLessEqual(abs(body[-1] - 96), 1)

    def test_authored_dds_chain(self):
        # The independent 4x4, 2x2 and 1x1 red values are not downsampled versions of each other.
        levels = [bytes([v, 255 - v, 90, 211]) * n for v, n in [(21, 16), (173, 4), (47, 1)]]
        (self.work / "input.dds").write_bytes(dds(4, 4, levels, 28))
        self.run_tool("-CookTexture", "mask", "input.dds", "out.dds")
        fmt, mips, body = layout((self.work / "out.dds").read_bytes())
        self.assertEqual((fmt, mips, len(body)), (80, 3, 24))
        for i, sample in enumerate([21, 173, 47]):
            # Decode BC4 texel 0 without relying on the encoder's choice of endpoint indices.
            a, b = body[i*8:i*8+2]
            palette = ([a, b] + [round(((7-j)*a+j*b)/7) for j in range(1, 7)] if a > b else
                       [a, b] + [round(((5-j)*a+j*b)/5) for j in range(1, 5)] + [0, 255])
            self.assertLessEqual(abs(palette[body[i*8+2] & 7] - sample), 1)

    def test_bgra(self):
        """Keep exact unassociated colour codes in a single BGRA8 level."""
        # Include hidden RGB, partial opacity and a block-aligned size eligible for BC in other modes.
        original = bytes([13, 34, 52, 0, 211, 12, 233, 76, 19, 69, 17, 255, 4, 3, 2, 1]) * 4
        (self.work / "input.png").write_bytes(png(4, 4, original))
        self.run_tool("-CookTexture", "bgra", "input.png", "out.dds")
        data = (self.work / "out.dds").read_bytes()
        self.assertEqual(layout(data), (87, 1, bytes([52, 34, 13, 0, 233, 12, 211, 76, 17, 69, 19, 255, 2, 3, 4, 1]) * 4))
        self.assertEqual(struct.unpack_from("<I", data, 144)[0], 1)

    def test_material_uses_and_cache(self):
        # One GB bitmap is both a scalar view and a colour view. Model normals use XY regardless of the source's blue lane.
        gb = bytes([255, 62, 181, 255])*16
        alpha = bytes(v for i in range(16) for v in (73, 99, 154, (i*97 + (i*i)*13) % 256))
        assets = [gb, bytes([138, 139, 255, 255])*16, bytes([148, 162, 212, 255])*16, alpha, bytes([127])*16]
        for i, samples in enumerate(assets):
            (self.work / f"{i}.png").write_bytes(png(4, 4, samples, 1 if i == 4 else 4))

        # The same odd-size source must resize for opaque colour, but not change the dimensions of mask coverage.
        odd = bytes([100, 200, 80, 0, 101, 201, 81, 255])*12
        (self.work / "5.png").write_bytes(png(4, 6, odd))

        # Baseline 8x8 grayscale JPEG: one all-zero DCT block, with a single code each for DC zero and end of block.
        table = b"\x01" + bytes(16)
        jpeg = (b"\xff\xd8\xff\xdb\x00\x43\x00" + bytes([1])*64 + b"\xff\xc0\x00\x0b\x08\x00\x08\x00\x08\x01\x01\x11\x00"
                + b"\xff\xc4\x00\x26\x00" + table + b"\x10" + table + b"\xff\xda\x00\x08\x01\x01\x00\x00\x3f\x00\x3f\xff\xd9")
        (self.work / "6.jpeg").write_bytes(jpeg)
        positions = struct.pack("<9f", 0, 0, 0, 1, 0, 0, 0, 1, 0)
        mats = [{"pbrMetallicRoughness": {"baseColorTexture": {"index": 0}, "metallicRoughnessTexture": {"index": 0}},
                 "normalTexture": {"index": 1}, "emissiveTexture": {"index": 0}},
                {"normalTexture": {"index": 2}}, {"alphaMode": "MASK", "pbrMetallicRoughness": {"baseColorTexture": {"index": 3}}},
                {"pbrMetallicRoughness": {"baseColorTexture": {"index": 4}}}]
        mats.extend({"alphaMode": mode, "pbrMetallicRoughness": {"baseColorTexture": {"index": index}}}
                    for index, mode in [(3, "OPAQUE"), (3, "BLEND"), (5, "OPAQUE"), (5, "MASK"), (6, "OPAQUE")])
        scene = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0}],
                 "buffers": [{"uri": "data:application/octet-stream;base64," + base64.b64encode(positions).decode(), "byteLength": len(positions)}],
                 "bufferViews": [{"buffer": 0, "byteLength": len(positions)}], "accessors": [{"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"}],
                 "meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "material": i} for i in range(len(mats))]}], "materials": mats,
                 "images": [{"uri": f"{i}.png"} for i in range(6)] + [{"uri": "6.jpeg"}], "textures": [{"source": i} for i in range(7)]}
        (self.work / "model.gltf").write_text(json.dumps(scene))
        # A normal caller path, not a verbatim path: both cold staging files and warm records exceed legacy MAX_PATH.
        cache = Path("cache", "first-" + "a"*74, "second-" + "b"*74, "third-" + "c"*74)
        self.env.update(P3D_PACK_LINEAR_MAPS="1", P3D_COMPRESS_MATERIAL_MAPS="1", P3D_TEXTURE_CACHE=str(Path("unused", "..") / cache))
        cache_dir = self.verbatim_work / cache
        self.run_tool("-TextureDir", "payloads", "-fi", "model.gltf", "-fo", "model.p3d")
        model = (self.work / "model.p3d").read_bytes()
        entries = [(m[0].decode(), *struct.unpack_from("<BxH", model, m.end())) for m in re.finditer(rb"[0-9a-f]{16}\.dds", model)]
        self.assertEqual(len(entries), 12)
        payloads = {p.name: p.read_bytes() for p in (self.work / "payloads").iterdir()}
        self.assertEqual(set(payloads), {n for n, _, _ in entries})
        by_slot = [(slot, flags, layout(payloads[name])[0]) for name, slot, flags in entries]
        self.assertIn((7, 4, 83), by_slot)       # GB from BC5, force red white
        self.assertEqual(by_slot.count((4, 2, 83)), 2)  # XY from BC5, green-up retained
        self.assertEqual(by_slot.count((1, 0, 61)), 2)  # grayscale PNG and JPEG stay single-channel
        self.assertEqual(by_slot.count((1, 0, 99)), 3)
        self.assertIn(next(n for n, t, f in entries if t == 8), [n for n, t, f in entries if t == 1])
        strict = [layout(payloads[n]) for n, t, f in entries if t == 1 and f == 1]
        self.assertCountEqual(strict, [(29, 1, alpha), (29, 1, alpha), (29, 1, odd)])
        self.assertIn((8, 4), [struct.unpack_from("<II", data, 12) for data in payloads.values() if layout(data)[0] == 99])
        stamps = {p.name: p.stat().st_mtime_ns for p in cache_dir.glob("*.cook")}
        self.run_tool("-TextureDir", "fresh", "-fi", "model.gltf", "-fo", "again.p3d")
        self.assertTrue(stamps)
        self.assertEqual(stamps, {p.name: p.stat().st_mtime_ns for p in cache_dir.glob("*.cook")})
        self.assertEqual((self.work/"again.p3d").read_bytes(), model)
        self.assertEqual({p.name: p.read_bytes() for p in (self.work / "fresh").iterdir()}, payloads)

        # A previous-generation P3D references a lossless RG backing, but the material actually consumes those bytes as GB.
        image = (self.work/"0.png").read_bytes()
        buffer = positions + image
        scene["buffers"][0] = {"uri": "data:application/octet-stream;base64," + base64.b64encode(buffer).decode(), "byteLength": len(buffer)}
        scene["bufferViews"].append({"buffer": 0, "byteOffset": len(positions), "byteLength": len(image)})
        scene["images"] = [{"bufferView": 1, "mimeType": "image/png"}]
        scene["textures"] = [{"source": 0}]
        scene["materials"] = [{"pbrMetallicRoughness": {"metallicRoughnessTexture": {"index": 0}}}]
        scene["meshes"][0]["primitives"] = scene["meshes"][0]["primitives"][:1]
        (self.work/"embedded.gltf").write_text(json.dumps(scene))
        self.env.update(P3D_PACK_LINEAR_MAPS="1", P3D_COMPRESS_MATERIAL_MAPS="0")
        self.run_tool("-TextureDir", "old", "-fi", "embedded.gltf", "-fo", "old/packed.p3d")
        original_dds, = (self.work/"old").glob("*.dds")
        self.assertEqual(layout(original_dds.read_bytes()), (49, 1, bytes([62, 181])*16))
        self.env.update(P3D_COMPRESS_MATERIAL_MAPS="1")
        self.run_tool("-TextureDir", "new", "-fi", "old/packed.p3d", "-fo", "new.p3d")
        cooked_dds, = (self.work/"new").glob("*.dds")
        self.assertEqual(layout(cooked_dds.read_bytes())[:2], (83, 1))
        converted = (self.work/"new.p3d").read_bytes()
        pos = converted.index(cooked_dds.name.encode()) + len(cooked_dds.name)
        self.assertEqual(struct.unpack_from("<BxH", converted, pos), (7, 4))


if __name__ == "__main__":
    unittest.main()
