"""Rylogic Asset Generator: View3D > Sidebar > Rylogic.

Choose a PNG/JPEG using the file picker or drop it in the 3D View with the sidebar visible. Pasted references last only until Blender exits.
Each submitted job keeps its own reference copies. Choose a file instead of pasting to reuse the reference across sessions.
The primary image is the front view. Additional Views lets you include back, left and right independently for each stage.
By default only texturing uses extra views. Enable them for geometry when the views agree on shape and pose.
Enable online access and connect once through the browser. Windows DPAPI protects the renewable Studio grant in local app data.
Disconnect revokes the grant at Tripo and removes the local credential. Listing Studio tools never submits jobs.
Generation and texturing use Studio credits and require separate approval.
Generate an editable draft or start with your own meshes. In Object Mode, select the parts to keep and approve them
for texturing. Each submission creates a new job folder. The final asset.blend contains just the approved static
surfaces (evaluated, triangulated, world transforms baked) and packed materials. The editing file is never saved over.
The textured return appears in its own collection. Toggle visibility in the Outliner to compare it with the hidden source meshes.
To recover after uploads finish, select the job directory containing uploads.json and resume. Remaining steps may spend Studio credits.
"""

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import textwrap
import time

import bpy

from . import asset, studio

bl_info = {
	"name": "Rylogic Asset Generator",
	"author": "Rylogic",
	"version": (1, 6, 1),
	"blender": (4, 2, 0),
	"location": "View3D > Sidebar > Rylogic",
	"description": "Generate editable Tripo drafts and texture approved static meshes",
	"category": "Object",
}

_running = None
_status = ""
_studio_status = ""
_submitted = {}
GUIDES = ("back", "left", "right")


class RylogicAssetSettings(bpy.types.PropertyGroup):
	"""Per-scene authoring choices without Studio credentials."""
	reference: bpy.props.StringProperty(name="Reference", subtype="FILE_PATH")
	back: bpy.props.StringProperty(name="Back", subtype="FILE_PATH")
	left: bpy.props.StringProperty(name="Left", subtype="FILE_PATH")
	right: bpy.props.StringProperty(name="Right", subtype="FILE_PATH")
	geometry_views: bpy.props.BoolProperty(name="Use for geometry", description="Generate the draft from all populated views. Use consistent shapes and poses", default=False)
	texture_views: bpy.props.BoolProperty(name="Use for texturing", description="Guide texturing of the selected meshes with all populated views", default=True)
	output: bpy.props.StringProperty(name="Output", subtype="DIR_PATH")
	model: bpy.props.EnumProperty(name="Geometry", items=[("v3.5-20261108", "H3.5", ""), ("v3.1-20260211", "H3.1", "")])
	faces: bpy.props.IntProperty(name="Triangle target", default=20000, min=500, max=2000000)
	quality: bpy.props.EnumProperty(name="Textures", items=[("standard", "Standard (2K)", ""), ("detailed", "Detailed (4K)", ""), ("extreme", "Extreme (8K)", "")])
	keep_uv: bpy.props.BoolProperty(name="Keep active UVs on import", description="Requires an active UV map on every selected mesh")
	delight: bpy.props.BoolProperty(name="Remove baked lighting", default=True)
	job: bpy.props.StringProperty(name="Job", subtype="DIR_PATH", options={"SKIP_SAVE"})


def References(settings, stage):
	"""List exactly the views shown for approval and included in a new job."""
	# Ignore unused paths even if a guide from another stage no longer exists.
	views = {"front": settings.reference}
	if {"geometry": settings.geometry_views, "texture": settings.texture_views}[stage]:
		views.update((side, getattr(settings, side)) for side in GUIDES if getattr(settings, side))
	return views


def Reference(path):
	"""Validate the local reference before selecting or submitting it."""
	# Recheck at submission because the file may have changed since selection.
	image = Path(bpy.path.abspath(path))
	if not image.is_file() or image.suffix.lower() not in (".png", ".jpg", ".jpeg") or not 0 < image.stat().st_size <= 20 * 1024**2:
		raise ValueError("Choose a PNG or JPEG up to 20 MiB")
	return image


def SavePaste(image):
	"""Keep a pasted reference available for the current Blender session."""
	# Blender removes its session directory on exit. Give each paste a distinct path so replacing one view never overwrites another.
	with tempfile.NamedTemporaryFile(dir=bpy.app.tempdir, prefix="clipboard-", suffix=".png", delete=False) as file:
		path = Path(file.name)
	try:
		image.file_format = "PNG"
		image.save(filepath=str(path))
		return Reference(str(path))
	except (OSError, RuntimeError, ValueError):
		path.unlink(missing_ok=True)
		raise


def Paste(context):
	"""Capture a native clipboard image without changing the user's editor or image selection."""
	# Blender's clipboard operator polls for an Image Editor, even when invoked from the sidebar.
	area = context.area
	if not area or area.type != "VIEW_3D":
		raise ValueError("Paste a reference from the 3D View")
	previous = area.ui_type
	image = None
	try:
		area.type = "IMAGE_EDITOR"
		editor = area.spaces.active
		original = editor.image
		try:
			# The sidebar region belongs to the previous editor. Use the new editor's own window for the native paste.
			window = next(region for region in area.regions if region.type == "WINDOW")
			with context.temp_override(area=area, region=window):
				# An empty clipboard is not a request to reuse the editor's previous image.
				if not bpy.ops.image.clipboard_paste.poll() or "FINISHED" not in bpy.ops.image.clipboard_paste():
					raise ValueError("No compatible image on the clipboard")
			if not editor.image or editor.image == original:
				raise ValueError("Blender did not create a clipboard image")
			image = editor.image
			return SavePaste(image)
		finally:
			editor.image = original
	finally:
		area.ui_type = previous
		if image:
			bpy.data.images.remove(image)


class RYLOGIC_OT_asset_reference(bpy.types.Operator):
	"""Choose a local reference without starting a Tripo job."""
	bl_idname = "rylogic.asset_reference"
	bl_label = "Use as Rylogic Asset Reference"
	filepath: bpy.props.StringProperty(subtype="FILE_PATH", options={"SKIP_SAVE"})
	filter_glob: bpy.props.StringProperty(default="*.png;*.jpg;*.jpeg", options={"HIDDEN"})
	paste: bpy.props.BoolProperty(options={"HIDDEN", "SKIP_SAVE"})
	slot: bpy.props.EnumProperty(items=[(name, name.title(), "") for name in ("reference", *GUIDES)], default="reference", options={"HIDDEN", "SKIP_SAVE"})

	def invoke(self, context, event):
		"""A drop supplies the path directly; a click opens Blender's file picker."""
		# Pasting never opens the file browser.
		if self.filepath or self.paste:
			return self.execute(context)
		context.window_manager.fileselect_add(self)
		return {"RUNNING_MODAL"}

	def execute(self, context):
		"""Keep the previous reference if the new selection fails."""
		# Each slot holds a path, whether the image is temporary or chosen from disk.
		try:
			path = Paste(context) if self.paste else Reference(self.filepath)
			setattr(context.scene.rylogic_asset, self.slot, str(path))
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
	with log_path.open("wb") as log:
		process = subprocess.Popen([str(python), "-I", str(worker), str(folder), action], env=env,
			stdout=log, stderr=subprocess.STDOUT, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
	_running = process, log_path, context.scene, is_check, time.monotonic()
	if is_check:
		_studio_status = "Disconnecting..." if action.startswith("disconnect") else "Connecting to Studio..."
	else:
		_status = "Connecting to Tripo Studio..."
	bpy.app.timers.register(Poll, first_interval=1, persistent=True)


def Finish(context, folder):
	"""Load an editable draft or publish the checked result, never both."""
	# The job manifest, not the current panel choices, describes the downloaded asset.
	job = json.loads((folder / "job.json").read_text())
	name = {"geometry": "Studio Draft", "texture": "Studio Textured"}[job["stage"]]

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
		return "Draft ready. Edit or texture the selected meshes."

	# Only hide the actual submitted objects after a successful import. Never infer them from names or the current selection on resume.
	submitted = _submitted.pop((context.scene.session_uid, folder), set())
	for obj in context.view_layer.objects:
		if obj.session_uid in submitted:
			obj.hide_set(True)
	if (folder / "asset.blend").exists():
		return f"Imported {collection.name}. Existing asset.blend unchanged."
	try:
		asset.Package(folder, meshes)
	except ValueError as error:
		return f"Review {collection.name}. No asset.blend: {error}"
	return f"{collection.name} ready. Verified asset.blend saved."


def Poll():
	"""Update the sidebar and finish on Blender's main thread only in the submitting scene."""
	# A user may have changed scenes or entered Edit Mode while waiting.
	global _running, _status, _studio_status
	process, log_path, scene, is_check, started = _running
	try:
		code = process.poll()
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
		for window in bpy.context.window_manager.windows:
			for area in window.screen.areas:
				if area.type == "VIEW_3D":
					area.tag_redraw()


class RYLOGIC_OT_asset_job(bpy.types.Operator):
	"""Generate a new draft, approve selected meshes for texturing, or resume a known task."""
	bl_idname = "rylogic.asset_job"
	bl_label = "Rylogic Asset Generator"
	stage: bpy.props.EnumProperty(items=[("geometry", "Geometry", ""), ("texture", "Texture", ""), ("resume", "Resume", ""), ("connect", "Connect", ""), ("disconnect", "Disconnect", ""), ("studio_assets", "List Studio Asset Tools", "")])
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
			# Include hidden panel selections so approval covers every upload.
			for side, path in References(settings, self.stage).items():
				self.layout.label(text=f"Upload {side}: {bpy.path.abspath(path)}")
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
			images = {}
			for side, path in References(settings, self.stage).items():
				# Identify the invalid view before creating a job or uploading anything.
				try:
					images[side] = Reference(path)
				except ValueError as error:
					raise ValueError(f"{side.title()}: {error}") from error
			if self.stage == "geometry" and settings.model.startswith("v3.1-") and settings.faces > 1000000:
				raise ValueError("HD v3.1 standard supports at most 1,000,000 triangles")
			output = Path(bpy.path.abspath(settings.output))
			if not settings.output or not output.is_dir():
				raise ValueError("Choose an existing output directory")
			folder = Path(tempfile.mkdtemp(prefix=self.stage + "-", dir=output))
			# Name snapshots by view so files from different folders cannot collide.
			references = {}
			for side, image in images.items():
				references[side] = side + image.suffix.lower()
				shutil.copyfile(image, folder / references[side])
			if self.stage == "texture":
				submitted = asset.Snapshot(context, folder, settings.keep_uv)
				if (folder / "approved.glb").stat().st_size > 100 * 1024**2:
					raise ValueError("Approved GLB exceeds Studio's 100 MiB limit")
			job = dict(stage=self.stage, references=references, model=settings.model, faces=settings.faces, quality=settings.quality, delight=settings.delight, keep_uv=settings.keep_uv)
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
		layout.prop(settings, "reference", text="Reference (Front)")
		row = layout.row(align=True)
		row.operator("rylogic.asset_reference", text="Open", icon="FILE_FOLDER")
		row.operator("rylogic.asset_reference", text="Paste", icon="PASTEDOWN").paste = True

		# FILE_PATH supplies a native Open button beside each editable path.
		header, body = layout.panel("rylogic_asset_guides", default_closed=True)
		count = sum(bool(getattr(settings, side)) for side in GUIDES)
		header.label(text=f"Additional Views ({count})")
		if body:
			# Rough texture guides need not constrain the shape of a new draft.
			for side in GUIDES:
				row = body.row(align=True)
				row.prop(settings, side)
				paste = row.operator("rylogic.asset_reference", text="", icon="PASTEDOWN")
				paste.slot = side
				paste.paste = True
			body.prop(settings, "geometry_views")
			body.prop(settings, "texture_views")

		# Keep all authoring choices together before the two submission buttons.
		box = layout.box()
		box.label(text="Settings")
		box.prop(settings, "model")
		box.prop(settings, "faces", text="Triangle Limit")
		box.prop(settings, "quality", text="Resolution")
		box.prop(settings, "keep_uv")
		box.prop(settings, "delight")
		jobs = layout.column()
		jobs.enabled = connected
		jobs.operator("rylogic.asset_job", text="Generate Draft").stage = "geometry"
		jobs.operator("rylogic.asset_job", text="Approve Draft").stage = "texture"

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


_classes = (RylogicAssetSettings, RYLOGIC_OT_asset_reference, RYLOGIC_FH_asset_reference, RYLOGIC_OT_asset_job, RYLOGIC_PT_asset_generator)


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
	_running = None
	_submitted.clear()
	del bpy.types.Scene.rylogic_asset
	for cls in reversed(_classes):
		bpy.utils.unregister_class(cls)
