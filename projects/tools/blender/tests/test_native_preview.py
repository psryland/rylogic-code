"""Transport failures must be explicit and must not strand a native preview worker."""

import importlib.util
from pathlib import Path
import sys

import pytest


_spec = importlib.util.spec_from_file_location("native_preview", Path(__file__).parent.parent / "rylogic-procedural-animation" / "native_preview.py")
_module = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_module)


def test_configuration_is_sent_only_on_input_changes():
	"""Playback sends phases alone; edits and removal of optional inputs replace the complete native configuration."""
	# Echo the wire request so this test checks actual bytes received by the subprocess, not a local cache field.
	script = "import sys,json\nfor line in sys.stdin:\n r=json.loads(line); print(json.dumps({'success':True,'request':r}),flush=True)"
	client = _module.Client([sys.executable, "-u", "-c", script], timeout_s=2)
	request = {"rig": {"limit": 1}, "gait": {}, "activity": "strike", "target": {"position": [0, 1, 0]}, "times": [0.2], "goal_times": []}
	try:
		# Phase order and output selection do not invalidate the stationary setup.
		first = client.Request(request)["request"]
		assert first["configuration"]["target"] == request["target"]
		request.update(times=[0.6, 0.1], diagnostics_only=True)
		assert client.Request(request)["request"] == {"times": [0.6, 0.1], "goal_times": [], "diagnostics_only": True}
		request["rig"]["limit"] = 2
		assert client.Request(request)["request"]["configuration"]["rig"] == {"limit": 2}
		request.pop("target")
		assert "target" not in client.Request(request)["request"]["configuration"]
	finally:
		# No worker survives a failed assertion.
		client.Close()


def test_rejected_sample_resends_configuration():
	"""A rejected sample can follow an accepted configuration, so the next request must resynchronize native state."""
	# Simulate configuration acceptance followed by a sampling error, as a native time-domain rejection does.
	script = "import sys,json\nfor line in sys.stdin:\n r=json.loads(line); print(json.dumps({'success':False,'error':'Invalid phase'} if r['times']==[1] else {'success':True,'request':r}),flush=True)"
	client = _module.Client([sys.executable, "-u", "-c", script], timeout_s=2)
	request = {"rig": {}, "gait": {}, "activity": "first", "times": [0.2]}
	try:
		# Returning to the earlier configuration must not sample a newly installed, failed revision.
		client.Request(request)
		with pytest.raises(ValueError, match="Invalid phase"):
			client.Request({**request, "activity": "second", "times": [1]})
		assert client.Request(request)["request"]["configuration"]["activity"] == "first"
	finally:
		# The recovery assertion owns the same single subprocess.
		client.Close()


def test_round_trip_and_native_validation():
	"""A rejected sample must not corrupt the following valid request."""
	# Exercise the real pipe client without depending on Blender or a particular native build.
	script = "import sys,json\nfor line in sys.stdin:\n r=json.loads(line); print(json.dumps({'success':True,'samples':r['times']} if r['times'] else {'success':False,'error':'Invalid strike keys'}),flush=True)"
	client = _module.Client([sys.executable, "-u", "-c", script], timeout_s=2)
	try:
		# Native errors are actionable, not successful empty responses.
		with pytest.raises(ValueError, match="Invalid strike keys"):
			# The next request must still be matched with its own response.
			client.Request({"times": []})
		assert client.Request({"times": [0.6, 0.1]})["samples"] == [0.6, 0.1]
	finally:
		# Cleanup also covers test failures.
		client.Close()
	assert client.process.poll() is not None


def test_timeout_kills_only_owned_worker():
	"""An unresponsive preview is bounded by the caller's interaction deadline."""
	# A worker that never answers must not hang Blender.
	client = _module.Client([sys.executable, "-u", "-c", "import time; time.sleep(60)"], timeout_s=0.05)
	with pytest.raises(ValueError, match="did not respond"):
		# The request timeout also closes the client.
		client.Request({"times": [0.6], "rig": "x" * 1_000_000})
	assert client.process.poll() is not None
	client.Close()


def test_native_crash_reports_stderr():
	"""A loader or assertion failure retains its native diagnostic."""
	# Exit after reading the request so writing stdin cannot race process shutdown.
	client = _module.Client([sys.executable, "-u", "-c", "import sys; sys.stdin.readline(); sys.stderr.write('Native rig assertion'); sys.exit(3)"], timeout_s=2)
	try:
		# EOF is not a rest pose or a successful sample.
		with pytest.raises(ValueError, match="Native rig assertion"):
			# The diagnostic comes from the child, not from an invented fallback.
			client.Request({"times": [0.6]})
	finally:
		# Reap a worker that exited with a nonzero code.
		client.Close()


def test_non_json_response_is_an_error():
	"""An older executable's help text is not mistaken for a preview response."""
	# Pointing at a stale packaged p3d should produce an explicit compatibility error.
	client = _module.Client([sys.executable, "-u", "-c", "import sys; sys.stdin.readline(); print('p3d usage',flush=True)"], timeout_s=2)
	with pytest.raises(ValueError, match="communication failed"):
		# Parsing failure shuts down the incompatible worker.
		client.Request({"times": [0.6]})
	assert client.process.poll() is not None


def test_wrong_json_protocol_is_an_error():
	"""Valid JSON from an incompatible tool must not be accepted as a pose."""
	# A JSON array has no success/error envelope.
	client = _module.Client([sys.executable, "-u", "-c", "import sys; sys.stdin.readline(); print('[]',flush=True)"], timeout_s=2)
	with pytest.raises(ValueError, match="invalid response"):
		# The incompatible worker is closed rather than retained for another sample.
		client.Request({"times": [0.6]})
	assert client.process.poll() is not None


def test_early_exit_preserves_native_diagnostic():
	"""An executable that rejects preview mode must report its actual error even when writing the rig hits a broken pipe."""
	# A payload larger than the pipe forces the failed write path when the child exits without reading stdin.
	client = _module.Client([sys.executable, "-u", "-c", "import sys; sys.stderr.write('Unknown command line option: -PreviewActivity\\n'); sys.exit(7)"], timeout_s=2)
	try:
		# Native stderr must survive cleanup, rather than being replaced by the OS pipe error.
		with pytest.raises(ValueError) as caught:
			# Large real rigs can hit this race even if a small capability probe happens to write successfully.
			client.Request({"rig": "x" * 1_000_000})
		message = str(caught.value)
		assert "Unknown command line option: -PreviewActivity" in message
		assert sys.executable in message
		assert "Exit code: 7" in message
		assert client.process.poll() == 7
	finally:
		# Cleanup remains safe after Request already closed the failed worker.
		client.Close()
