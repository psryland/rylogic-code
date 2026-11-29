"""Exercise the packaged p3d CLI using authored bytes only. Run from the repository root."""
import base64
import json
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

    def test_material_uses_and_cache(self):
        # One GB bitmap is both a scalar view and a colour view. The non-white-Z normal must never be treated as XY.
        gb = bytes([255, 62, 181, 255])*16
        assets = [gb, bytes([138, 139, 255, 255])*16, bytes([255, 129, 128, 255])*16,
                  bytes((i*97 + (i*i)*13) % 256 for i in range(64)), bytes(127 for _ in range(16))]
        for i, samples in enumerate(assets):
            (self.work / f"{i}.png").write_bytes(png(4, 4, samples, 1 if i == 4 else 4))
        positions = struct.pack("<9f", 0, 0, 0, 1, 0, 0, 0, 1, 0)
        mats = [{"pbrMetallicRoughness": {"baseColorTexture": {"index": 0}, "metallicRoughnessTexture": {"index": 0}},
                 "normalTexture": {"index": 1}, "emissiveTexture": {"index": 0}},
                {"normalTexture": {"index": 2}}, {"alphaMode": "MASK", "pbrMetallicRoughness": {"baseColorTexture": {"index": 3}}},
                {"pbrMetallicRoughness": {"baseColorTexture": {"index": 4}}}]
        scene = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0}],
                 "buffers": [{"uri": "data:application/octet-stream;base64," + base64.b64encode(positions).decode(), "byteLength": len(positions)}],
                 "bufferViews": [{"buffer": 0, "byteLength": len(positions)}], "accessors": [{"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"}],
                 "meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "material": i} for i in range(len(mats))]}], "materials": mats,
                 "images": [{"uri": f"{i}.png"} for i in range(len(assets))], "textures": [{"source": i} for i in range(len(assets))]}
        (self.work / "model.gltf").write_text(json.dumps(scene))
        # A normal caller path, not a verbatim path: both cold staging files and warm records exceed legacy MAX_PATH.
        cache = Path("cache", "first-" + "a"*74, "second-" + "b"*74, "third-" + "c"*74)
        self.env.update(P3D_COMPRESS_MATERIAL_MAPS="1", P3D_TEXTURE_CACHE=str(Path("unused", "..") / cache))
        cache_dir = self.verbatim_work / cache
        self.run_tool("-TextureDir", "payloads", "-fi", "model.gltf", "-fo", "model.p3d")
        model = (self.work / "model.p3d").read_bytes()
        entries = [(m[0].decode(), *struct.unpack_from("<BxH", model, m.end())) for m in re.finditer(rb"[0-9a-f]{16}\.(?:dds|png)", model)]
        by_slot = [(slot, flags, name[-3:], layout((self.work/"payloads"/name).read_bytes())[0] if name.endswith("dds") else 0)
                   for name, slot, flags in entries]
        self.assertIn((7, 4, "dds", 83), by_slot)       # GB from BC5, force red white
        self.assertIn((4, 2|16, "dds", 83), by_slot)    # XY from BC5, force Z white, green-up retained
        self.assertTrue(any(t == 4 and fmt == 98 and f == 2 for t, f, _, fmt in by_slot), by_slot)
        self.assertIn((1, 1, "png", 0), by_slot)       # alpha rejection retains original bytes
        self.assertIn((1, 0, "png", 0), by_slot)       # true grayscale colour keeps the original shading
        self.assertIn((1, 0, "dds", 99), by_slot)
        self.assertEqual(next(n for n, t, f in entries if t == 1 and n.endswith("dds")), next(n for n, t, f in entries if t == 8))
        stamps = {p.name: p.stat().st_mtime_ns for p in cache_dir.glob("*.cook")}
        self.run_tool("-TextureDir", "fresh", "-fi", "model.gltf", "-fo", "again.p3d")
        self.assertTrue(stamps)
        self.assertEqual(stamps, {p.name: p.stat().st_mtime_ns for p in cache_dir.glob("*.cook")})
        self.assertEqual((self.work/"again.p3d").read_bytes(), model)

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
