"""One Studio connection protected by Windows DPAPI for the current user."""

from contextlib import contextmanager
import ctypes as ct
from ctypes import wintypes as win
import json
import os
from pathlib import Path


class Blob(ct.Structure):
	"""Windows DATA_BLOB used for both plaintext and protected data."""

	_fields_ = [("size", win.DWORD), ("data", ct.c_void_p)]


if os.name == "nt":
	# The optional arguments are null. In particular, never select machine-wide protection.
	crypt = ct.WinDLL("Crypt32", use_last_error=True)
	kernel = ct.WinDLL("Kernel32", use_last_error=True)
	for operation in (crypt.CryptProtectData, crypt.CryptUnprotectData):
		operation.argtypes = [ct.POINTER(Blob), ct.c_void_p, ct.c_void_p, ct.c_void_p, ct.c_void_p, win.DWORD, ct.POINTER(Blob)]
		operation.restype = win.BOOL
	kernel.LocalFree.argtypes = [ct.c_void_p]
	kernel.LocalFree.restype = ct.c_void_p


def Target():
	"""Keep the grant outside Blender projects, job folders and roaming preferences."""
	# Never fall back to plaintext storage.
	if os.name != "nt":
		raise RuntimeError("Studio connections require Windows DPAPI")
	return Path(os.environ["LOCALAPPDATA"]) / "Rylogic" / "Blender" / "TripoStudio.dpapi"


def Transform(operation, data):
	"""Copy a DPAPI result into Python and release the Windows allocation."""
	# Workers have no desktop UI. A failed operation must return an error rather than prompt.
	buffer = ct.create_string_buffer(data)
	source = Blob(len(data), ct.addressof(buffer))
	result = Blob()
	try:
		if not operation(ct.byref(source), None, None, None, None, 1, ct.byref(result)):
			raise ct.WinError(ct.get_last_error())
		return ct.string_at(result.data, result.size)
	finally:
		# Either buffer may contain the unencrypted grant.
		ct.memset(source.data, 0, source.size)
		if result.data:
			ct.memset(result.data, 0, result.size)
			kernel.LocalFree(result.data)


@contextmanager
def Locked():
	"""Serialize refresh-token rotation and disconnect across Blender workers."""
	# Windows releases the byte lock on close or process exit, even when the grant file is replaced.
	path = Target().with_suffix(".lock")
	path.parent.mkdir(parents=True, exist_ok=True)
	import msvcrt
	with path.open("a+b") as lock:
		try:
			msvcrt.locking(lock.fileno(), msvcrt.LK_LOCK, 1)
		except OSError as error:
			raise RuntimeError("Studio connection is busy in another Blender window. Try again.") from error
		yield


def Connected():
	"""Report local connection presence without decrypting anything in Blender."""
	# Only a worker contacts Studio to validate the saved grant.
	return Target().is_file()


def Read():
	"""Read the public client identifier and its current refresh token."""
	# Distinguish a missing grant from one Windows cannot decrypt.
	try:
		data = Target().read_bytes()
	except FileNotFoundError:
		return None
	try:
		grant = json.loads(Transform(crypt.CryptUnprotectData, data))
		return grant["client_id"], grant["refresh_token"]
	except (OSError, ValueError, KeyError, TypeError) as error:
		raise RuntimeError("Cannot read the saved Studio grant. Disconnect and reconnect.") from error


def Save(client_id, refresh):
	"""Atomically replace the protected grant while holding the connection lock."""
	# Protect before writing so even a failed write leaves no plaintext on disk.
	path = Target()
	data = json.dumps(dict(client_id=client_id, refresh_token=refresh)).encode()
	protected = Transform(crypt.CryptProtectData, data)
	temp = path.with_suffix(".tmp")
	try:
		temp.write_bytes(protected)
		temp.replace(path)
	finally:
		temp.unlink(missing_ok=True)


def Clear():
	"""Forget this connection, including any interrupted replacement."""
	# Repeated disconnects are harmless when the entry is already absent.
	path = Target()
	path.with_suffix(".tmp").unlink(missing_ok=True)
	path.unlink(missing_ok=True)
