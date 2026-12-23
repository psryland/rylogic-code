"""Rylogic Asset Generator: View3D > Sidebar > Rylogic.

Set TRIPO_API_KEY before launching Blender and enable online access. Choose a PNG/JPEG and a local output directory.
Generate an editable draft or start with your own meshes. In Object Mode, select the parts to keep and approve them
for texturing. Each submission creates a new job folder. The final asset.blend contains just the approved static
surfaces (evaluated, triangulated, world transforms baked) and packed materials. The editing file is never saved over.
To recover after interruption, select the job directory containing task.txt and resume, not a new paid submission.
"""

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import textwrap

import bpy

from . import asset

bl_info = {
	"name": "Rylogic Asset Generator",
	"author": "Rylogic",
	"version": (1, 0, 0),
	"blender": (4, 2, 0),
	"location": "View3D > Sidebar > Rylogic",
	"description": "Generate editable Tripo drafts and texture approved static meshes",
	"category": "Object",
}

_running = None
_status = ""


class RylogicAssetSettings(bpy.types.PropertyGroup):
	"""Per-scene authoring choices; the API key never belongs in a Blender file."""
	reference: bpy.props.StringProperty(name="Reference", subtype="FILE_PATH")
	output: bpy.props.StringProperty(name="Output", subtype="DIR_PATH")
	model: bpy.props.EnumProperty(name="Geometry", items=[("v3.5-20261108", "H3.5", ""), ("v3.1-20260211", "H3.1", "")])
	faces: bpy.props.IntProperty(name="Triangle limit", default=20000, min=1, max=1500000)
	quality: bpy.props.EnumProperty(name="Textures", items=[("standard", "Standard", ""), ("detailed", "Detailed", "")])
	delight: bpy.props.BoolProperty(name="Remove baked lighting", default=True)
	job: bpy.props.StringProperty(name="Job", subtype="DIR_PATH", options={"SKIP_SAVE"})


def Start(context, folder, action):
	"""Run network I/O in Blender's standalone Python, never on a Blender Python thread."""
	# Do not put credentials in process arguments, project settings, or job metadata.
	global _running, _status
	if not getattr(bpy.app, "online_access", True):
		raise ValueError("Enable Blender online access to use Tripo")
	if not os.environ.get("TRIPO_API_KEY"):
		raise ValueError("Set TRIPO_API_KEY before starting Blender")
	python = Path(sys.prefix) / ("bin/python.exe" if os.name == "nt" else f"bin/python{sys.version_info.major}.{sys.version_info.minor}")
	with (folder / "progress.log").open("wb") as log:
		process = subprocess.Popen([str(python), "-I", str(Path(__file__).with_name("tripo.py")), str(folder), action],
			stdout=log, stderr=subprocess.STDOUT, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
	_running = process, folder, context.scene
	_status = "Contacting Tripo..."
	bpy.app.timers.register(Poll, first_interval=1, persistent=True)


def Finish(context, folder):
	"""Load an editable draft or publish the checked result, never both."""
	# The job manifest, not the current panel choices, describes the downloaded asset.
	job = json.loads((folder / "job.json").read_text())
	if job["stage"] == "geometry":
		meshes = asset.Import(folder / "model.glb")
		bpy.ops.object.select_all(action="DESELECT")
		for obj in meshes:
			obj.select_set(True)
		context.view_layer.objects.active = meshes[0]
		return "Draft ready. Edit and select meshes to approve."
	if job["stage"] != "texture" or (folder / "asset.blend").exists():
		raise ValueError("Invalid or already packaged job")
	asset.Package(context, folder)
	return "Packed asset.blend in the job folder."


def Poll():
	"""Update the sidebar and finish on Blender's main thread only in the submitting scene."""
	# A user may have changed scenes or entered Edit Mode while waiting.
	global _running, _status
	process, folder, scene = _running
	try:
		code = process.poll()
		lines = (folder / "progress.log").read_text(errors="replace").splitlines()
		if code is None:
			if lines:
				_status = lines[-1]
			return 1
		_running = None
		if code:
			_status = lines[-1] if lines else "Worker failed; see progress.log"
		elif bpy.context.scene != scene or bpy.context.mode != "OBJECT":
			_status = "Return to the source scene in Object Mode and resume."
		else:
			_status = Finish(bpy.context, folder)
	except Exception as error:
		# Blender timers have no operator report channel; retain the reason on screen and the traceback in the console.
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
	stage: bpy.props.EnumProperty(items=[("geometry", "Geometry", ""), ("texture", "Texture", ""), ("resume", "Resume", "")])

	@classmethod
	def poll(cls, context):
		"""Only allow one active job and require committed mesh edits."""
		# The glTF operators require Object Mode.
		return _running is None and context.mode == "OBJECT"

	def invoke(self, context, event):
		"""Confirm each new upload and paid submission."""
		# Recovery never submits a new task.
		if self.stage == "resume":
			return self.execute(context)
		return context.window_manager.invoke_props_dialog(self, width=440, confirm_text="Upload and spend credits")

	def draw(self, context):
		"""Show what is leaving the machine before approval."""
		# Name the actual selection rather than implying the entire scene is uploaded.
		settings = context.scene.rylogic_asset
		self.layout.label(text="Send to Tripo: " + bpy.path.abspath(settings.reference))
		if self.stage == "texture":
			self.layout.label(text="Freeze selected meshes at this frame:")
			for obj in context.selected_objects:
				if obj.type == "MESH":
					self.layout.label(text=f"{obj.name} ({len(obj.data.loop_triangles):,} triangles before modifiers)", icon="MESH_DATA")
		self.layout.label(text="This creates a paid Tripo task.")

	def execute(self, context):
		"""Persist each request separately so retries never overwrite prior assets."""
		# Recovery requires a receipt or a complete local result, not just a draft manifest.
		global _status
		settings = context.scene.rylogic_asset
		try:
			if self.stage == "resume":
				folder = Path(bpy.path.abspath(settings.job))
				if not settings.job or not (folder / "task.txt").is_file():
					raise ValueError("Choose an existing job folder containing task.txt")
				if (folder / "model.glb").is_file():
					_status = Finish(context, folder)
				else:
					Start(context, folder, "resume")
				return {"FINISHED"}

			# Snapshot the reference as well as the geometry, so later source edits cannot affect this task.
			image = Path(bpy.path.abspath(settings.reference))
			if not image.is_file() or image.suffix.lower() not in (".png", ".jpg", ".jpeg") or not 0 < image.stat().st_size <= 20_000_000:
				raise ValueError("Choose a PNG or JPEG up to 20 MB")
			output = Path(bpy.path.abspath(settings.output))
			if not settings.output or not output.is_dir():
				raise ValueError("Choose an existing output directory")
			folder = Path(tempfile.mkdtemp(prefix=self.stage + "-", dir=output))
			settings.job = str(folder)
			reference = "reference" + image.suffix.lower()
			shutil.copyfile(image, folder / reference)
			if self.stage == "texture":
				asset.Snapshot(context, folder)
				if (folder / "approved.glb").stat().st_size > 150_000_000:
					raise ValueError("Approved GLB exceeds Tripo's 150 MB limit")
			job = dict(stage=self.stage, reference=reference, model=settings.model, faces=settings.faces, quality=settings.quality, delight=settings.delight)
			(folder / "job.json").write_text(json.dumps(job, indent=2))
			Start(context, folder, "submit")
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
		layout.prop(settings, "reference")
		layout.prop(settings, "output")
		box = layout.box()
		box.prop(settings, "model")
		box.prop(settings, "faces")
		box.operator("rylogic.asset_job", text="Generate Draft").stage = "geometry"
		box = layout.box()
		box.prop(settings, "quality")
		box.prop(settings, "delight")
		box.operator("rylogic.asset_job", text="Approve Selection and Texture").stage = "texture"
		row = layout.row()
		row.enabled = _running is None
		row.prop(settings, "job")
		if settings.job:
			layout.operator("wm.path_open", text="Open Job Folder", icon="FILE_FOLDER").filepath = bpy.path.abspath(settings.job)
		layout.operator("rylogic.asset_job", text="Resume Job").stage = "resume"
		if _status:
			for line in textwrap.wrap(_status, width=max(18, int(context.region.width / (8 * context.preferences.system.ui_scale)))):
				layout.label(text=line)


_classes = (RylogicAssetSettings, RYLOGIC_OT_asset_job, RYLOGIC_PT_asset_generator)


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
	del bpy.types.Scene.rylogic_asset
	for cls in reversed(_classes):
		bpy.utils.unregister_class(cls)
