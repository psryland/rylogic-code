"""Rylogic Asset Generator: View3D > Sidebar > Rylogic.

Choose a PNG/JPEG using the file picker or drop it in the 3D View with the sidebar visible. Pasted references last only until Blender exits.
Each submitted job keeps its own reference copies. Choose a file instead of pasting to reuse the reference across sessions.
Choose Single for a front reference or select the layout of one turnaround image for both geometry and texturing.
Copy 4 Views uses the active viewport's visibility and shading at a common orthographic scale: front, facing left, facing right, back.
During capture, studio lighting follows the camera instead of using fixed scene lights or world lighting. The editor settings are restored afterwards.
Use four equal columns, or a 2x2 grid (front/left above right/back). Ask the image generator to keep the layout without labels or gutters.
Check the labelled crops below Reference or in the credit confirmation. Each approved job splits its own full-resolution views.
Enable online access and connect once through the browser. Windows DPAPI protects the renewable Studio grant in local app data.
Disconnect revokes the grant at Tripo and removes the local credential. Listing Studio tools never submits jobs.
Geometry & Texture generates a finished model in one Studio request. Triangle target controls mesh density independently of texture resolution.
Defaults: H3.5, Ultra mesh quality, 50,000 triangles, 4K traditional PBR textures with lighting removed, no part segmentation.
New models and drafts request Blender Front (-Y) on export. Texture Selected preserves the approved mesh orientation.
Disable Remove baked lighting to retain the reference shading. For edits before texturing, choose Editable Draft, then Texture Selected in Object Mode.
Each submission requires credit approval and creates a new job folder. The finished asset.blend contains the generated model
or the approved static surfaces with packed materials. The editing file is never saved over.
Texture Selected hides the submitted meshes after import. Toggle visibility in the Outliner to compare them with the return.
To recover after uploads finish, select the job directory containing uploads.json and resume. Remaining steps may spend Studio credits.
Cancel stops local processing after the current request and prevents import. Accepted Studio tasks can still finish and cost credits.
"""

from contextlib import contextmanager
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import textwrap
import time
import uuid

import bpy
import bpy.utils.previews

from . import asset, studio, turnaround

bl_info = {
	"name": "Rylogic Asset Generator",
	"author": "Rylogic",
	"version": (1, 8, 2),
	"blender": (4, 2, 0),
	"location": "View3D > Sidebar > Rylogic",
	"description": "Generate textured Tripo models, editable drafts or textures for selected meshes",
	"category": "Object",
}

_running = None
_status = ""
_studio_status = ""
_submitted = {}
_previews = {}
WORKFLOWS = [
	("combined", "Geometry & Texture", "Generate geometry and PBR textures together from the reference"),
	("geometry", "Editable Draft", "Generate untextured geometry with a triangle limit for editing"),
	("texture", "Texture Selected", "Upload selected meshes for a separate texture pass"),
]


class RylogicAssetSettings(bpy.types.PropertyGroup):
	"""Per-scene authoring choices without Studio credentials."""
	reference: bpy.props.StringProperty(name="Reference", subtype="FILE_PATH")
	reference_layout: bpy.props.EnumProperty(name="Layout", items=[("SINGLE", "Single", "Front only"), ("ROW", "4 x 1", "Front, left, right, back"), ("GRID", "2 x 2", "Front and left above right and back")])
	output: bpy.props.StringProperty(name="Output", subtype="DIR_PATH")
	workflow: bpy.props.EnumProperty(name="Workflow", items=WORKFLOWS)
	model: bpy.props.EnumProperty(name="Geometry", items=[("v3.5-20261108", "H3.5", ""), ("v3.1-20260211", "H3.1", "")])
	ultra: bpy.props.BoolProperty(name="Ultra Mesh Quality", description="Use detailed geometry generation independently of the requested triangle count", default=True)
	faces: bpy.props.IntProperty(name="Triangle target", default=50000, min=500, max=5000000)
	quality: bpy.props.EnumProperty(name="Textures", items=[("standard", "Standard (2K)", ""), ("detailed", "Detailed (4K)", ""), ("extreme", "Extreme (8K)", "")], default="detailed")
	keep_uv: bpy.props.BoolProperty(name="Keep active UVs on import", description="Requires an active UV map on every selected mesh")
	delight: bpy.props.BoolProperty(name="Remove baked lighting", description="Ask Tripo to remove lighting from the reference before texturing. Disable to retain the original shading", default=True)
	job: bpy.props.StringProperty(name="Job", subtype="DIR_PATH", options={"SKIP_SAVE"})


def Reference(path, layout="SINGLE"):
	"""Validate the local reference before selecting or submitting it."""
	# Recheck at submission because the file may have changed since selection.
	image = Path(bpy.path.abspath(path))
	if not image.is_file() or image.suffix.lower() not in (".png", ".jpg", ".jpeg") or not image.stat().st_size:
		raise ValueError("Choose a non-empty PNG or JPEG")
	if layout == "SINGLE" and image.stat().st_size > 20 * 1024**2:
		raise ValueError("Each uploaded view must be at most 20 MiB")
	return image


def PreviewKey(settings):
	"""Identify the source and cropping choice, including edits made outside Blender."""
	# A missing file must never retain the old thumbnails.
	path = bpy.path.abspath(settings.reference)
	try:
		info = Path(path).stat()
		return path, settings.reference_layout, info.st_mtime_ns, info.st_size
	except OSError:
		return path, settings.reference_layout, None, None


def RefreshPreviews():
	"""Decode changed references outside panel drawing, where Blender permits image data changes."""
	# Keep only the current small icons for each visible scene, even across file loads.
	scenes = {window.scene.session_uid: window.scene for window in bpy.context.window_manager.windows}
	for uid in list(_previews):
		if uid not in scenes or not scenes[uid].rylogic_asset.reference:
			bpy.utils.previews.remove(_previews.pop(uid)[1])
	for uid, scene in scenes.items():
		settings = scene.rylogic_asset
		if not settings.reference:
			continue
		key = PreviewKey(settings)
		if uid in _previews:
			if _previews[uid][0] == key:
				continue
			bpy.utils.previews.remove(_previews.pop(uid)[1])

		# Cache errors too, so an unreadable image is not retried on every draw.
		icons = bpy.utils.previews.new()
		try:
			source = Reference(settings.reference, settings.reference_layout)
			turnaround.Thumbnails(source, settings.reference_layout, icons)
			_previews[uid] = (key, icons, "")
		except (OSError, RuntimeError, ValueError) as error:
			icons.clear()
			_previews[uid] = (key, icons, str(error))
	RedrawViews()


def DrawPreviews(layout, scene, columns):
	"""Show only the views matching the current reference and layout."""
	# File selection, paste, undo and layout changes all invalidate the same preview.
	settings = scene.rylogic_asset
	preview = _previews.get(scene.session_uid)
	if not settings.reference and not preview:
		return
	if not settings.reference or not preview or preview[0] != PreviewKey(settings):
		if not bpy.app.timers.is_registered(RefreshPreviews):
			bpy.app.timers.register(RefreshPreviews)
		if settings.reference:
			layout.label(text="Loading views...")
		return
	_, icons, error = preview
	if error:
		layout.label(text=error, icon="ERROR")
		return

	# A narrow sidebar fits two columns; the confirmation can show all four side by side.
	grid = layout.grid_flow(columns=min(columns, len(icons)), row_major=True, even_columns=True)
	for side, icon in icons.items():
		cell = grid.column(align=True)
		cell.alignment = "CENTER"
		cell.template_icon(icon_value=icon.icon_id, scale=4)
		cell.label(text=side.title())


def References(source, layout, folder):
	"""Snapshot the approved image as one or four named uploads."""
	# Preserve single images without re-encoding them.
	if layout == "SINGLE":
		name = "front" + source.suffix.lower()
		shutil.copyfile(source, folder / name)
		return {"front": name}

	# A sheet is local only. Apply Studio's file size limit to each actual upload.
	sheet = bpy.data.images.load(str(source), check_existing=False)
	try:
		views = turnaround.Split(sheet, layout, folder)
		for name in views.values():
			Reference(str(folder / name))
		return views
	finally:
		bpy.data.images.remove(sheet)


def SavePaste(image, layout="SINGLE"):
	"""Keep a pasted reference available for the current Blender session."""
	# Blender removes its session directory on exit. Keep previous pastes intact.
	if layout != "SINGLE":
		turnaround.CheckSize(*image.size, layout)
	with tempfile.NamedTemporaryFile(dir=bpy.app.tempdir, prefix="clipboard-", suffix=".png", delete=False) as file:
		path = Path(file.name)
	try:
		image.file_format = "PNG"
		image.save(filepath=str(path))
		return Reference(str(path), layout)
	except (OSError, RuntimeError, ValueError):
		path.unlink(missing_ok=True)
		raise


@contextmanager
def ClipboardEditor(context):
	"""Provide the Image Editor context required for native clipboard operations."""
	# Blender's clipboard operator polls for an Image Editor, even when invoked from the sidebar.
	area = context.area
	if not area or area.type != "VIEW_3D":
		raise ValueError("Use the clipboard from the 3D View")
	previous = area.ui_type
	try:
		area.type = "IMAGE_EDITOR"
		editor = area.spaces.active
		original = editor.image
		try:
			# The sidebar region belongs to the previous editor. Use the new editor's own window.
			window = next(region for region in area.regions if region.type == "WINDOW")
			with context.temp_override(area=area, region=window):
				yield editor
		finally:
			editor.image = original
	finally:
		area.ui_type = previous


def Paste(context):
	"""Save the clipboard reference without retaining image data blocks."""
	# An empty clipboard is not a request to reuse the editor's previous image.
	with ClipboardEditor(context) as editor:
		original = editor.image
		if not bpy.ops.image.clipboard_paste.poll() or "FINISHED" not in bpy.ops.image.clipboard_paste():
			raise ValueError("No compatible image on the clipboard")
		image = editor.image
		if not image or image == original:
			raise ValueError("Blender did not create a clipboard image")
	try:
		return SavePaste(image, context.scene.rylogic_asset.reference_layout)
	finally:
		bpy.data.images.remove(image)


class RYLOGIC_OT_asset_turnaround(bpy.types.Operator):
	"""Copy front, facing left, facing right and back with this viewport's visibility, shading and camera-relative studio lighting"""
	bl_idname = "rylogic.asset_turnaround"
	bl_label = "Copy 4 Views"

	def execute(self, context):
		"""Copy the current scene using the chosen sheet layout."""
		# Rendering and clipboard access are local and do not require Studio access.
		settings = context.scene.rylogic_asset
		try:
			if settings.reference_layout == "SINGLE":
				raise ValueError("Choose a four-view layout first")
			with turnaround.Render(context, settings.reference_layout) as sheet, ClipboardEditor(context) as editor:
				editor.image = sheet
				if not bpy.ops.image.clipboard_copy.poll() or "FINISHED" not in bpy.ops.image.clipboard_copy():
					raise RuntimeError("Could not copy the turnaround to the clipboard")
			self.report({"INFO"}, "Copied front, left, right, back")
		except (OSError, ValueError, RuntimeError) as error:
			self.report({"ERROR"}, str(error))
			return {"CANCELLED"}
		return {"FINISHED"}


class RYLOGIC_OT_asset_reference(bpy.types.Operator):
	"""Choose a local reference without starting a Tripo job."""
	bl_idname = "rylogic.asset_reference"
	bl_label = "Use as Rylogic Asset Reference"
	filepath: bpy.props.StringProperty(subtype="FILE_PATH", options={"SKIP_SAVE"})
	filter_glob: bpy.props.StringProperty(default="*.png;*.jpg;*.jpeg", options={"HIDDEN"})
	paste: bpy.props.BoolProperty(options={"HIDDEN", "SKIP_SAVE"})

	def invoke(self, context, event):
		"""A drop supplies the path directly; a click opens Blender's file picker."""
		# Pasting never opens the file browser.
		if self.filepath or self.paste:
			return self.execute(context)
		context.window_manager.fileselect_add(self)
		return {"RUNNING_MODAL"}

	def execute(self, context):
		"""Keep the previous reference if the new selection fails."""
		# File selection, drop and paste all replace the same reference.
		settings = context.scene.rylogic_asset
		try:
			path = Paste(context) if self.paste else Reference(self.filepath, settings.reference_layout)
			settings.reference = str(path)
		except (OSError, ValueError, RuntimeError) as error:
			self.report({"ERROR"}, str(error))
			return {"CANCELLED"}
		return {"FINISHED"}


class RYLOGIC_FH_asset_reference(bpy.types.FileHandler):
	"""Offer a reference drop alongside Blender's other 3D View image actions."""
	bl_idname = "RYLOGIC_FH_asset_reference"
	bl_label = "Rylogic Asset Reference"
	bl_import_operator = "rylogic.asset_reference"
	bl_file_extensions = ".png;.jpg;.jpeg"

	@classmethod
	def poll_drop(cls, context):
		"""Leave unrelated editors and views without a sidebar alone."""
		# Blender presents a choice if other handlers accept this image.
		return bool(context.area and context.area.type == "VIEW_3D" and context.area.spaces.active.show_region_ui)


def Start(context, folder, action):
	"""Run network I/O in Blender's standalone Python, never on a Blender Python thread."""
	# Do not put credentials in process arguments, project settings, or job metadata.
	global _running, _status, _studio_status
	if not getattr(bpy.app, "online_access", True):
		# The user must still be able to forget the credential offline.
		if action != "disconnect":
			raise ValueError("Enable Blender online access to use Tripo")
		action = "disconnect_local"
	is_check = action in studio.CONNECTION_ACTIONS
	python = Path(sys.prefix) / ("bin/python.exe" if os.name == "nt" else f"bin/python{sys.version_info.major}.{sys.version_info.minor}")
	worker = Path(__file__).with_name("studio.py" if is_check else "tripo.py")
	env = os.environ.copy()
	env.pop("TRIPO_API_KEY", None)
	# Connection actions share a data folder but not another Blender instance's status.
	log_path = folder / (f"studio-{os.getpid()}.log" if is_check else "progress.log")
	# Each resume gets a fresh signal, even if Blender exited before cleaning up a previous cancellation.
	args = [str(python), "-I", str(worker), str(folder), action]
	cancel_path = None
	if not is_check:
		cancel_path = folder / f"cancel-{uuid.uuid4().hex}"
		args.append(str(cancel_path))
	with log_path.open("wb") as log:
		process = subprocess.Popen(args, env=env,
			stdout=log, stderr=subprocess.STDOUT, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
	_running = process, log_path, context.scene, cancel_path, time.monotonic()
	if is_check:
		_studio_status = "Disconnecting..." if action.startswith("disconnect") else "Connecting to Studio..."
	else:
		_status = "Connecting to Tripo Studio..."
	bpy.app.timers.register(Poll, first_interval=1, persistent=True)


def Finish(context, folder):
	"""Load an editable draft or publish the checked result, never both."""
	# The job manifest, not the current panel choices, describes the downloaded asset.
	job = json.loads((folder / "job.json").read_text())
	name = {"combined": "Studio Model", "geometry": "Studio Draft", "texture": "Studio Textured"}[job["stage"]]

	# The importer scales by the scene's unit scale, but approved snapshots are exported at unit scale 1.
	# Import texture returns at that scale so an unchanged surface matches the approved coordinates.
	units = context.scene.unit_settings
	scale_length = units.scale_length
	if job["stage"] == "texture":
		units.scale_length = 1.0
	try:
		collection, meshes = asset.Import(context, folder / "model.glb", name)
	finally:
		units.scale_length = scale_length
	bpy.ops.object.select_all(action="DESELECT")
	for obj in meshes:
		obj.select_set(True)
	context.view_layer.objects.active = meshes[0]
	if job["stage"] == "geometry":
		return "Draft ready. Edit the meshes, then choose Texture Selected."

	# Only hide the actual submitted objects after a successful import. Never infer them from names or the current selection on resume.
	submitted = _submitted.pop((context.scene.session_uid, folder), set())
	for obj in context.view_layer.objects:
		if obj.session_uid in submitted:
			obj.hide_set(True)
	if (folder / "asset.blend").exists():
		return f"Imported {collection.name}. Existing asset.blend unchanged."
	try:
		asset.Package(folder, meshes, context.scene.unit_settings, generated=collection if job["stage"] == "combined" else None)
	except ValueError as error:
		return f"Review {collection.name}. No asset.blend: {error}"
	return f"{collection.name} ready. Verified asset.blend saved."


def Poll():
	"""Update the sidebar and finish on Blender's main thread only in the submitting scene."""
	# A user may have changed scenes or entered Edit Mode while waiting.
	global _running, _status, _studio_status
	process, log_path, scene, cancel_path, started = _running
	is_check = cancel_path is None
	try:
		code = process.poll()
		if not is_check and cancel_path.exists():
			# Cancellation also wins if the download finished just before the next timer tick.
			if code is None:
				return 0.25
			_running = None
			cancel_path.unlink()
			_status = "Cancelled locally. Accepted Studio tasks may still cost credits."
			if (log_path.parent / "uploads.json").is_file():
				_status += " Use Job Details > Resume Job to continue."
			return None
		lines = log_path.read_text(errors="replace").splitlines()
		if is_check:
			# Connection actions never import a model or change a resumable job's status.
			if lines:
				_studio_status = lines[-1]
			if code is None:
				return 1
			_running = None
			if not lines or (code and not _studio_status.startswith("Studio:")):
				_studio_status = f"Studio connection failed; see {log_path.name}"
			elif not code and _studio_status in ("Studio connection verified.", "Disconnected."):
				_studio_status = ""
			if not code:
				log_path.unlink(missing_ok=True)
			return None
		if code is None:
			if lines:
				# The log keeps provider state and task IDs; the panel shows the phase and actual elapsed time.
				phase = lines[-1].split(": ", 1)[0]
				elapsed = int(time.monotonic() - started)
				_status = f"{phase}  {elapsed // 60}:{elapsed % 60:02d}"
			return 1
		_running = None
		if code:
			_status = lines[-1] if lines else "Worker failed; see progress.log"
		elif bpy.context.scene != scene or bpy.context.mode != "OBJECT":
			_status = "Return to the source scene in Object Mode and resume."
		else:
			_status = Finish(bpy.context, log_path.parent)
	except Exception as error:
		# Blender timers have no operator report channel; retain the reason on screen and the traceback in the console.
		if is_check:
			_studio_status = str(error)
		else:
			_status = str(error)
		_running = None
		raise
	finally:
		RedrawViews()


def RedrawViews():
	"""Refresh the asset sidebar after a timer updates its contents."""
	# A scene may be visible in several windows.
	for window in bpy.context.window_manager.windows:
		for area in window.screen.areas:
			if area.type == "VIEW_3D":
				area.tag_redraw()


class RYLOGIC_OT_asset_cancel(bpy.types.Operator):
	"""Stop local processing and skip import. Tripo may still finish and charge for accepted tasks"""
	bl_idname = "rylogic.asset_cancel"
	bl_label = "Cancel"

	@classmethod
	def poll(cls, context):
		"""Allow cancellation in any mode, but never during connection management."""
		# Only model workers receive a cancellation path.
		return _running is not None and _running[3] is not None and not _running[3].exists()

	def execute(self, context):
		"""Ask the worker to stop without interrupting receipt writes."""
		# Keep the job locked until the timer observes the worker's exit.
		global _status
		try:
			_running[3].touch()
		except OSError as error:
			self.report({"ERROR"}, f"Cannot cancel job: {error}")
			return {"CANCELLED"}
		_status = "Cancelling locally after the current request..."
		RedrawViews()
		return {"FINISHED"}


class RYLOGIC_OT_asset_job(bpy.types.Operator):
	"""Generate a model, texture selected meshes, or resume a known task."""
	bl_idname = "rylogic.asset_job"
	bl_label = "Rylogic Asset Generator"
	stage: bpy.props.EnumProperty(items=[*WORKFLOWS, ("resume", "Resume", ""), ("connect", "Connect", ""), ("disconnect", "Disconnect", ""), ("studio_assets", "List Studio Asset Tools", "")])
	confirmed: bpy.props.BoolProperty(name="I approve these Studio steps and credit use", options={"SKIP_SAVE"})
	retrieve: bpy.props.BoolProperty(options={"HIDDEN", "SKIP_SAVE"})

	@classmethod
	def poll(cls, context):
		"""Only allow one active job and require committed mesh edits."""
		# The glTF operators require Object Mode.
		return _running is None and context.mode == "OBJECT"

	def invoke(self, context, event):
		"""Confirm each new upload and paid submission."""
		# A resumed import can still have a billable texture step outstanding.
		if self.stage == "disconnect":
			return context.window_manager.invoke_confirm(self, event, title="Disconnect Studio for all Blender instances?", message="Revoke Tripo access and remove the saved Windows credential.", confirm_text="Disconnect")
		if self.stage in studio.CONNECTION_ACTIONS:
			return self.execute(context)
		self.confirmed = False
		self.retrieve = False
		if self.stage == "resume":
			# A local file needs neither Studio consent nor an export.
			job = context.scene.rylogic_asset.job
			if not job:
				self.report({"ERROR"}, "Choose a Studio job folder")
				return {"CANCELLED"}
			folder = Path(bpy.path.abspath(job))
			try:
				action = studio.ResumeAction(folder)
			except (OSError, ValueError, KeyError, TypeError) as error:
				self.report({"ERROR"}, str(error))
				return {"CANCELLED"}
			if action == "local":
				return self.execute(context)
			self.retrieve = action == "studio_retrieve"
			if self.retrieve:
				return context.window_manager.invoke_props_dialog(self, width=440, confirm_text="Retrieve Result")
		if self.stage != "resume" and context.scene.rylogic_asset.reference:
			# Show the current crops immediately, even if a sidebar refresh is pending.
			RefreshPreviews()
		return context.window_manager.invoke_props_dialog(self, width=500, confirm_text="Continue with Studio")

	def draw(self, context):
		"""Show what is leaving the machine before approval."""
		# Name the actual selection rather than implying the entire scene is uploaded.
		settings = context.scene.rylogic_asset
		if self.stage == "resume":
			self.layout.label(text="Resume: " + bpy.path.abspath(settings.job))
			if self.retrieve:
				# An existing intent is recovered by lookup, even if the original response was lost.
				self.layout.label(text="No new generation or texturing charge.", icon="INFO")
				self.layout.label(text="A new export may count toward your plan limit.")
				return
			self.layout.label(text="Generation or texturing still needs to be submitted.")
		else:
			# Identify the source and the exact layout that will be uploaded.
			self.layout.label(text=bpy.path.abspath(settings.reference))
			self.layout.label(text={"SINGLE": "Upload front only", "ROW": "Upload 4 x 1: front, left, right, back", "GRID": "Upload 2 x 2: front, left above right, back"}[settings.reference_layout])
			DrawPreviews(self.layout, context.scene, 4)
		if self.stage == "combined":
			# Confirm the saved scene's actual choices, which can differ from the defaults.
			resolution = {"standard": "2K", "detailed": "4K", "extreme": "8K"}[settings.quality]
			self.layout.label(text=f"{settings.model}, {'Ultra' if settings.ultra else 'Standard'} mesh, target {settings.faces:,} triangles.")
			self.layout.label(text=f"{resolution} PBR, Remove Lighting: {'On' if settings.delight else 'Off'}, Generate in Parts: Off.")
			self.layout.label(text="No selected meshes will be uploaded.")
		if self.stage == "geometry":
			self.layout.label(text=f"Generate {settings.model}, target {settings.faces:,} triangles, then export GLB.")
		if self.stage == "texture":
			self.layout.label(text=f"Upload and import selected meshes, texture ({settings.quality}), then export GLB:")
			for obj in context.selected_objects:
				if obj.type == "MESH":
					self.layout.label(text=f"{obj.name} ({len(obj.data.loop_triangles):,} triangles before modifiers)", icon="MESH_DATA")
		self.layout.label(text="Uses Studio credits. Export limits may apply.", icon="ERROR")
		self.layout.prop(self, "confirmed")

	def execute(self, context):
		"""Persist each request separately so retries never overwrite prior assets."""
		# Recovery requires a receipt or a complete local result, not just a draft manifest.
		global _status
		settings = context.scene.rylogic_asset
		try:
			if self.stage in studio.CONNECTION_ACTIONS:
				# Keep diagnostics outside saved projects and do not replace a resumable job.
				folder = Path(bpy.utils.user_resource("DATAFILES", path="rylogic-asset-generator", create=True))
				Start(context, folder, self.stage)
				return {"FINISHED"}
			action = "studio_submit"
			if self.stage == "resume":
				# Recheck on confirmation so a changed folder cannot turn a lookup into a purchase.
				if not settings.job:
					raise ValueError("Choose a Studio job folder")
				folder = Path(bpy.path.abspath(settings.job))
				action = studio.ResumeAction(folder)
				if action == "local":
					_status = Finish(context, folder)
					return {"FINISHED"}
			if not studio.credentials.Connected():
				raise ValueError("Connect to Tripo Studio first.")
			if action != "studio_retrieve" and not self.confirmed:
				raise ValueError("Confirm Studio credit use before continuing")
			self.confirmed = False
			if self.stage == "resume":
				Start(context, folder, action)
				return {"FINISHED"}

			# Snapshot the reference as well as the geometry, so later source edits cannot affect this task.
			source = Reference(settings.reference, settings.reference_layout)
			if self.stage != "texture":
				# Studio limits depend on both the HD model and the geometry detail tier.
				ultra = self.stage == "combined" and settings.ultra
				limit = {"v3.1-20260211": 2000000 if ultra else 1000000, "v3.5-20261108": 5000000 if ultra else 2000000}[settings.model]
				if settings.faces > limit:
					raise ValueError(f"The selected model and mesh quality support at most {limit:,} triangles")
			output = Path(bpy.path.abspath(settings.output))
			if not settings.output or not output.is_dir():
				raise ValueError("Choose an existing output directory")
			folder = Path(tempfile.mkdtemp(prefix=self.stage + "-", dir=output))
			references = References(source, settings.reference_layout, folder)
			if self.stage == "texture":
				submitted = asset.Snapshot(context, folder, settings.keep_uv)
				if (folder / "approved.glb").stat().st_size > 100 * 1024**2:
					raise ValueError("Approved GLB exceeds Studio's 100 MiB limit")
			# Record only the options that affect the approved operation.
			job = dict(stage=self.stage, references=references)
			if self.stage == "combined":
				job.update(geometry_quality="detailed" if settings.ultra else "standard")
			if self.stage != "texture":
				job.update(model=settings.model, faces=settings.faces)
			else:
				job.update(keep_uv=settings.keep_uv)
			if self.stage != "geometry":
				job.update(quality=settings.quality, delight=settings.delight)
			(folder / "job.json").write_text(json.dumps(job, indent=2))
			Start(context, folder, action)
			if self.stage == "texture":
				_submitted[context.scene.session_uid, folder] = submitted
			settings.job = str(folder)
		except (OSError, ValueError, RuntimeError, KeyError, TypeError) as error:
			self.report({"ERROR"}, str(error))
			return {"CANCELLED"}
		return {"FINISHED"}


class RYLOGIC_PT_asset_generator(bpy.types.Panel):
	"""Shared authoring controls in the Rylogic sidebar."""
	bl_label = "Rylogic Asset Generator"
	bl_idname = "RYLOGIC_PT_asset_generator"
	bl_space_type = "VIEW_3D"
	bl_region_type = "UI"
	bl_category = "Rylogic"

	def draw(self, context):
		"""Keep geometry generation optional for artists bringing their own models."""
		# A single explicit approval applies to the selection at submission time.
		layout = self.layout
		settings = context.scene.rylogic_asset
		width = max(18, int(context.region.width / (8 * context.preferences.system.ui_scale)))
		# Indicate a locally saved connection, not live server availability.
		row = layout.row(align=True)
		try:
			connected = studio.credentials.Connected()
		except (OSError, RuntimeError) as error:
			connected = False
			for line in textwrap.wrap(str(error), width=width):
				layout.label(text=line, icon="ERROR")
		row.label(text="Studio connected" if connected else "Not connected", icon="LINKED" if connected else "UNLINKED")
		if connected:
			row.operator("rylogic.asset_job", text="Disconnect").stage = "disconnect"
		else:
			row.operator("rylogic.asset_job", text="Connect").stage = "connect"
		for line in textwrap.wrap(_studio_status, width=width):
			layout.label(text=line)
		layout.prop(settings, "output", text="Output Folder")
		box = layout.box()
		box.prop(settings, "reference_layout", expand=True)
		if settings.reference_layout != "SINGLE":
			box.label(text="Front / Left / Right / Back")
			box.operator("rylogic.asset_turnaround", icon="COPYDOWN")
		# The file path already includes Blender's native browse button.
		row = box.row(align=True)
		row.prop(settings, "reference")
		row.operator("rylogic.asset_reference", text="Paste", icon="PASTEDOWN").paste = True
		DrawPreviews(box, context.scene, 2)

		# Mesh density and texture resolution are independent choices.
		box = layout.box()
		box.prop(settings, "workflow")
		if settings.workflow != "texture":
			box.prop(settings, "model")
			if settings.workflow == "combined":
				box.prop(settings, "ultra")
			box.prop(settings, "faces")
		else:
			box.prop(settings, "keep_uv")
		if settings.workflow != "geometry":
			box.prop(settings, "quality")
			box.prop(settings, "delight")
		if _running is not None and _running[3] is not None:
			# The active worker is independent of the current selection, workflow and connection.
			layout.operator("rylogic.asset_cancel", icon="CANCEL")
		else:
			jobs = layout.column()
			jobs.enabled = connected
			label = {"combined": "Generate Model", "geometry": "Generate Draft", "texture": "Texture Selected"}[settings.workflow]
			jobs.operator("rylogic.asset_job", text=label).stage = settings.workflow

		# Keep the active step and completion message visible without expanding job details.
		status = layout.box()
		status.label(text="Status", icon="TIME" if _running else "INFO")
		for line in textwrap.wrap(_status or "Ready", width=width):
			status.label(text=line)
		header, body = layout.panel("rylogic_asset_recovery", default_closed=True)
		header.label(text="Job Details")
		if body:
			row = body.row()
			row.enabled = _running is None
			row.prop(settings, "job")
			if settings.job:
				body.operator("wm.path_open", text="Open Job Folder", icon="FILE_FOLDER").filepath = bpy.path.abspath(settings.job)
				body.operator("rylogic.asset_job", text="Resume Job").stage = "resume"

		# Catalogue diagnostics are optional and never submit jobs.
		header, body = layout.panel("rylogic_asset_diagnostics", default_closed=True)
		header.label(text="Studio Diagnostics")
		if body:
			row = body.row()
			row.enabled = connected
			row.operator("rylogic.asset_job", text="List Studio Asset Tools").stage = "studio_assets"

			# The report is written only after a complete catalogue response.
			report = bpy.utils.user_resource("DATAFILES", path="rylogic-asset-generator")
			if report and (Path(report) / "studio-asset-tools.json").is_file():
				body.operator("wm.path_open", text="Open Studio Report Folder").filepath = report


_classes = (RylogicAssetSettings, RYLOGIC_OT_asset_reference, RYLOGIC_OT_asset_turnaround, RYLOGIC_FH_asset_reference, RYLOGIC_OT_asset_job, RYLOGIC_OT_asset_cancel, RYLOGIC_PT_asset_generator)


def register():
	"""Install the sidebar and scene settings."""
	# Register the property group before referencing it on Scene.
	for cls in _classes:
		bpy.utils.register_class(cls)
	bpy.types.Scene.rylogic_asset = bpy.props.PointerProperty(type=RylogicAssetSettings)


def unregister():
	"""Detach from active jobs without cancelling a paid remote task."""
	# The worker can finish in its job folder and the result can be resumed later.
	global _running
	if bpy.app.timers.is_registered(Poll):
		bpy.app.timers.unregister(Poll)
	if bpy.app.timers.is_registered(RefreshPreviews):
		bpy.app.timers.unregister(RefreshPreviews)
	for _, icons, _ in _previews.values():
		bpy.utils.previews.remove(icons)
	_previews.clear()
	_running = None
	_submitted.clear()
	del bpy.types.Scene.rylogic_asset
	for cls in reversed(_classes):
		bpy.utils.unregister_class(cls)
