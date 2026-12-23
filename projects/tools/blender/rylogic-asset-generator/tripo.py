"""Tripo v3 worker. Run outside Blender so network waits never block the editor or touch bpy."""

import json
import os
from pathlib import Path
import secrets
import shutil
import sys
import time
import urllib.error
import urllib.parse
import urllib.request


def Request(endpoint, payload=None, content_type="application/json"):
	"""Call a Tripo endpoint once. Never retry potentially billable submissions."""
	# Keep authorization on the API origin, never on model downloads or redirects.
	request = urllib.request.Request("https://openapi.tripo3d.com/v3/" + endpoint, payload)
	request.add_unredirected_header("Authorization", "Bearer " + os.environ["TRIPO_API_KEY"])
	if payload is not None:
		request.add_header("Content-Type", content_type)

	# Service errors can arrive either as HTTP errors or within a successful HTTP response.
	try:
		with urllib.request.urlopen(request, timeout=120) as response:
			result = json.load(response)
	except urllib.error.HTTPError as error:
		raise RuntimeError(f"Tripo HTTP {error.code}: {error.reason}") from error
	if result["code"] != 0:
		raise RuntimeError(f"Tripo {result['code']}: {result.get('message', 'Request failed')}")

	return result["data"]


def Upload(path):
	"""Upload one local reference or approved model and return its file token."""
	# Only send generated file names, not the user's local source path.
	boundary = secrets.token_hex(16)
	header = f'--{boundary}\r\nContent-Disposition: form-data; name="file"; filename="{path.name}"\r\nContent-Type: application/octet-stream\r\n\r\n'
	body = header.encode() + path.read_bytes() + f"\r\n--{boundary}--\r\n".encode()
	return Request("files", body, "multipart/form-data; boundary=" + boundary)["file_token"]


def Run(folder, action):
	"""Submit a new job or resume an existing task without paying for it again."""
	# Persist the receipt before polling so a lost connection does not require a second submission.
	job = json.loads((folder / "job.json").read_text())
	receipt = folder / "task.txt"
	if action == "submit":
		if receipt.exists():
			raise ValueError("Job already submitted; resume instead")
		image = Upload(folder / job["reference"])
		if job["stage"] == "geometry":
			endpoint = "generation/image-to-model"
			params = dict(input=image, model=job["model"], face_limit=job["faces"], texture=False, pbr=False)
		elif job["stage"] == "texture":
			endpoint = "models/texture"
			params = dict(input=Upload(folder / "approved.glb"), texture_prompt={"image": image}, texture_quality=job["quality"],
				model="v3.5-20260815", pbr=True, delight=job["delight"], texture_alignment="geometry")
		else:
			raise ValueError("Unknown generation stage")
		task = Request(endpoint, json.dumps(params).encode())
		receipt.write_text(task["task_id"])
	elif action != "resume":
		raise ValueError("Expected submit or resume")

	# Only a successful task has a downloadable model. Keep incomplete downloads out of the importer.
	task_id = receipt.read_text()
	deadline = time.monotonic() + 1800
	while time.monotonic() < deadline:
		task = Request("tasks/" + urllib.parse.quote(task_id, safe=""))
		status = task["status"]
		print(status, task.get("progress", 0), "%", flush=True)
		if status == "success":
			output = task["output"]
			url = output["model_url"]
			if urllib.parse.urlsplit(url).scheme != "https":
				raise ValueError("Expected an HTTPS model download")

			# Tripo may normalize an uploaded model (normalized = original * scale + translation, in glTF space).
			# Record it before publishing the model so the importer can map the result back to the approved coordinates.
			normalize = folder / f"normalize.{os.getpid()}.part"
			normalize.write_text(json.dumps(dict(scale=output.get("normalize_scale", 1.0), translation=output.get("normalize_translation", [0.0, 0.0, 0.0]))))
			normalize.replace(folder / "normalize.json")

			# Download into a worker-specific file, so an overlapping worker cannot alter it, and reject early EOF,
			# which chunked reads report as a normal end of stream. Publish only a complete model.
			part = folder / f"model.{os.getpid()}.part"
			try:
				with urllib.request.urlopen(url, timeout=120) as response, part.open("wb") as stream:
					shutil.copyfileobj(response, stream)
					expected = response.headers.get("Content-Length")
					if expected is not None and stream.tell() != int(expected):
						raise RuntimeError(f"Incomplete model download ({stream.tell()} of {expected} bytes). Resume to download again.")
				part.replace(folder / "model.glb")
			finally:
				part.unlink(missing_ok=True)
			return
		if status in ("failed", "cancelled", "banned", "expired"):
			raise RuntimeError(f"{status}: {task.get('error_message') or task.get('error_code') or task_id}")
		time.sleep(4)

	raise TimeoutError(f"Polling timed out. Resume task {task_id}.")


if __name__ == "__main__":
	# Surface the worker failure in the job log, not in a hidden console window.
	Run(Path(sys.argv[1]), sys.argv[2])
