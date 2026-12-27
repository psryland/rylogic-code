"""Confirmed Studio jobs. Run outside Blender so network waits never block the editor or touch bpy."""

import json
import os
from pathlib import Path
import sys
import time
import urllib.parse
import urllib.request
import uuid

# Blender starts this worker with -I, which excludes the script directory.
if __name__ == "__main__":
	sys.path.insert(0, str(Path(__file__).resolve().parent))
import studio


_cancel_path = None


def CheckCancelled():
	"""Stop this worker at a safe boundary without abandoning an in-flight receipt."""
	# One standalone worker owns one invocation, including when resuming an existing job.
	if _cancel_path is not None and _cancel_path.exists():
		print("Cancelled locally", flush=True)
		raise SystemExit(0)


def Call(send, name, **arguments):
	"""Read one MCP tool result without exposing signed links or provider messages in the log."""
	# MCP supports both structured results and JSON encoded in a text block.
	result = send("tools/call", dict(name=name, arguments=arguments))
	if result.get("isError"):
		raise RuntimeError(f"Studio rejected {name}. Check your Studio account and task history.")
	data = result.get("structuredContent")
	if data is None:
		text, = [item["text"] for item in result["content"] if item["type"] == "text"]
		data = json.loads(text)
	if not isinstance(data, dict) or data.get("error"):
		raise RuntimeError(f"Unexpected Studio result from {name}")
	return data


def Upload(send, path):
	"""PUT the snapshot to Studio's signed destination without sending MCP credentials."""
	# Only send generated file names, not the user's local source path.
	CheckCancelled()
	size = path.stat().st_size
	if path.suffix == ".glb":
		content_type = "application/octet-stream"
		grant = Call(send, "tripo_create_model_upload_grant", size_bytes=size, format="glb")["upload_grant"]
	else:
		content_type = "image/png" if path.suffix == ".png" else "image/jpeg"
		grant = Call(send, "tripo_create_image_upload_grant", size_bytes=size, content_type=content_type)["upload_grant"]

	# urllib refuses redirects for PUT. Never forward the signed headers to a second destination.
	CheckCancelled()
	url = grant["upload_url"]
	if urllib.parse.urlsplit(url).scheme != "https":
		raise ValueError("Expected an HTTPS upload grant")
	with path.open("rb") as stream:
		headers = {"Content-Type": content_type, **grant.get("required_headers", {}), "Content-Length": str(size)}
		request = urllib.request.Request(url, stream, headers, method="PUT")
		with studio.Open(request, "Studio upload", timeout=120) as response:
			if not 200 <= response.status < 300:
				raise RuntimeError("Studio upload failed")
	return grant["object_key"]


def Task(send, folder, name, *, allow_submit=True, **arguments):
	"""Start each operation once; recover an uncertain outcome by its original idempotency key."""
	# Exclusive creation prevents overlapping workers from both submitting the same step.
	CheckCancelled()
	intent = folder / (name + ".key")
	receipt = folder / (name + ".task")
	label = {
		"tripo_image_to_model": "Generating model",
		"tripo_multiview_to_model": "Generating multi-view model",
		"tripo_import_model": "Importing approved meshes",
		"tripo_texture_model": "Texturing meshes",
		"tripo_export_model": "Exporting GLB",
	}[name]
	print(label, flush=True)
	# An interrupted receipt write can leave an empty file. Treat it as missing so the saved key can still recover the task.
	task_id = receipt.read_text() if receipt.exists() else ""
	if not task_id:
		# Retrieval cannot reserve a new intent, even if the original key disappears after the dialog.
		try:
			stream = intent.open("x") if allow_submit else None
		except FileExistsError:
			stream = None
		if stream is None:
			# A lost response is not permission to repeat a possibly billable request.
			result = Call(send, "tripo_get_model_task_by_idempotency_key", creation_tool=name, idempotency_key=intent.read_text())
		else:
			# Persist the key before the first request and the receipt before polling.
			with stream:
				key = str(uuid.uuid4())
				stream.write(key)
			result = Call(send, name, idempotency_key=key, **arguments)
		task_id = result.get("task", result)["task_id"]
		receipt.write_text(task_id)

	# Wait only for this task. A timeout leaves its receipt available for Resume.
	deadline = time.monotonic() + 1800
	while time.monotonic() < deadline:
		# Record the task ID before honouring cancellation so Resume never repeats a purchase.
		CheckCancelled()
		task = Call(send, "tripo_get_model_task", task_id=task_id)["task"]
		status = task["status"]
		print(f"{label}: {status} ({task_id})", flush=True)
		if status == "success":
			return task
		# Studio reports intermediate phases such as "submit". Only terminal states end the bounded poll.
		if status in ("fail", "expire", "cancel", "failed", "expired", "cancelled", "canceled", "banned"):
			raise RuntimeError(f"{name}: {status} ({task_id})")
		time.sleep(4)
	raise TimeoutError(f"Polling timed out. Resume task {task_id}.")


def Download(folder, url):
	"""Publish only a complete GLB, never a partial transfer or an error page."""
	# Signed storage links are separate from the authenticated MCP transport.
	CheckCancelled()
	if urllib.parse.urlsplit(url).scheme != "https":
		raise ValueError("Expected an HTTPS model download")
	part = folder / f"model.{os.getpid()}.part"
	try:
		# A chunked read may reach EOF without raising even when the declared size is larger.
		with studio.Open(urllib.request.Request(url), "Studio download", timeout=120) as response, part.open("wb") as stream:
			while chunk := response.read(1024 * 1024):
				# Leave partial files to the same cleanup path as a failed download.
				CheckCancelled()
				stream.write(chunk)
			expected = response.headers.get("Content-Length")
			if expected is not None and stream.tell() != int(expected):
				raise RuntimeError("Incomplete model download. Resume to download again.")
		with part.open("rb") as stream:
			header = stream.read(12)
			if header[:8] != b"glTF\x02\x00\x00\x00" or int.from_bytes(header[8:], "little") != part.stat().st_size:
				raise ValueError("Studio did not return a complete GLB. Resume to download again.")
		part.replace(folder / "model.glb")
	finally:
		part.unlink(missing_ok=True)


def Run(folder, action):
	"""Run a confirmed generation or import/texture job through GLB export and download."""
	# Resume uses uploaded object keys, never paths supplied by a saved project for new uploads.
	job = json.loads((folder / "job.json").read_text())
	stage = job["stage"]
	if stage not in ("combined", "geometry", "texture"):
		raise ValueError("Unknown Studio stage")
	uploads = folder / "uploads.json"
	if action in ("studio_resume", "studio_retrieve"):
		keys = json.loads(uploads.read_text())
	elif action != "studio_submit" or uploads.exists():
		raise ValueError("Expected a new submission or an existing Studio job")

	# Access tokens and signed URLs stay in this worker. All uploads finish before any paid task.
	CheckCancelled()
	send = studio.Connect(studio.Authorize())
	if action == "studio_submit":
		# The manifest contains only the views approved for this stage.
		images = {}
		for side, filename in job["references"].items():
			print(f"Uploading {side} image", flush=True)
			images[side] = Upload(send, folder / filename)
		keys = dict(images=images) if len(images) > 1 else dict(image=images["front"])
		if stage == "texture":
			# Only texturing takes a snapshot of the edited model.
			print("Uploading approved meshes", flush=True)
			keys["model"] = Upload(send, folder / "approved.glb")
		with uploads.open("x") as stream:
			json.dump(keys, stream)

	# Studio uses distinct task, model and export identifiers. Never texture the pre-edit draft.
	tool = studio.CreationTool(stage, keys)
	if action == "studio_retrieve":
		# A submitted task already identifies its inputs. Never repeat the import or purchase.
		task = Task(send, folder, tool, allow_submit=False)
	elif stage in ("combined", "geometry"):
		# Geometry takes named views directly, unlike texturing's nested images field.
		if "images" in keys:
			# A saved upload record must not supply arbitrary generation options.
			views = keys["images"]
			if not isinstance(views, dict) or "front" not in views or len(views) < 2 or views.keys() - {"front", "back", "left", "right"}:
				raise ValueError("Invalid Studio geometry views")
		else:
			views = dict(image_key=keys["image"])
		# Without an explicit target Studio defaults to one or two million triangles.
		options = dict(texture=stage == "combined")
		if stage == "combined":
			# Traditional supports 4K; Studio's seamless mode is restricted to 2K. Parts require texture off.
			options.update(geometry_quality=job["geometry_quality"], pbr=True, texture_mode="traditional", texture_quality=job["quality"], delight=job["delight"])
		task = Task(send, folder, tool, family="hd", model_version=job["model"], face_limit=job["faces"], **options, **views)
	else:
		imported = Task(send, folder, "tripo_import_model", resource_key=keys["model"], skip_normalization=True, use_original_uv=job["keep_uv"])
		source, = imported["model_ids"]
		# Resume uses the original uploaded views, never the current Blender settings.
		guidance = dict(images=keys["images"]) if "images" in keys else dict(image_key=keys["image"])
		task = Task(send, folder, tool, source_model_id=source, texture_quality=job["quality"], delight=job["delight"], texture_alignment="geometry", **guidance)

	# Refresh the signed link for the same export on resume, not a new export.
	model, = task["model_ids"]
	# Match Blender Front instead of Studio's +X. A retextured mesh already has artist-approved coordinates.
	orientation = {} if stage == "texture" else dict(export_orientation="-y")
	export = Task(send, folder, "tripo_export_model", source_model_id=model, format="glb", pack_uv=False, **orientation)
	print("Downloading GLB", flush=True)
	CheckCancelled()
	result = Call(send, "tripo_get_model_export", export_id=export["export_id"])
	Download(folder, result.get("export", result)["download_url"])


if __name__ == "__main__":
	# Do not print raw responses, signed URLs or traceback locals to the job log.
	try:
		_cancel_path = Path(sys.argv[3])
		Run(Path(sys.argv[1]), sys.argv[2])
	except (OSError, ValueError, RuntimeError, KeyError, TypeError) as error:
		sys.exit(f"Studio job failed: {error}")
