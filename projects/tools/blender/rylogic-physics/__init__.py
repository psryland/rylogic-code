"""Rylogic Physics: a sidebar panel that turns meshes into collision proxies and exclusion volumes, and checks them as an exporter will.

The panel edits the Blender data described in 'physics_desc.py': the Rigid Body collision shape, the 'physics_material' and 'exclude' custom
properties, the 'COL_'/'EXC_' name prefixes, and the collection's 'shell_thickness_mm'. It checks objects with the same 'physics_desc' functions
that exporters use, so an object that the panel accepts is an object that the export accepts.

Physics materials come from the nearest 'physics-materials.json' in the '.blend' file's folder or a parent folder. A project supplies its own table
there; the panel lists its materials and reloads it when it changes. See 'physics_desc.py' for the table's format.

Using the panel (View3D > Sidebar > Rylogic > Rylogic Physics):
	1. Select one or more meshes, choose a Shape and a Material, and press 'Make Collider'. Each mesh gets passive Rigid Body settings with the
	   shape, the material, and the 'COL_' prefix. A primitive shape's origin is moved to the centre of its mesh bounds without moving the mesh.
	2. For an exclusion volume, choose a Shape and what it Removes, and press 'Make Exclusion Volume'. Cylinders are not exclusion shapes.
	3. 'Clear Physics' removes the Rigid Body settings, the role properties and the prefix.
	4. The active mesh's box shows its role and lets its shape, material or target be changed. Press 'Check Physics' to report the current
	   described shape or the reason export would reject it. Export always validates again.
	5. Each collection holding the active object shows its shell thickness. 0 makes the body solid.
"""

import os
from pathlib import Path

import bpy
from mathutils import Matrix, Vector

from . import physics_desc

bl_info = {
	"name": "Rylogic Physics",
	"author": "Rylogic",
	"version": (1, 0, 0),
	"blender": (4, 2, 0),
	"location": "View3D > Sidebar > Rylogic",
	"description": "Make and check collision proxies and exclusion volumes for Rylogic physics",
	"category": "Physics",
}

# Labels for the exclusion targets
EXCLUSION_TARGET_LABELS = {"terrain": "Terrain", "water": "Water", "both": "Terrain and water"}

# Custom properties that give an object a physics role; clearing a role removes them
ROLE_PROPERTIES = (physics_desc.MATERIAL_PROPERTY, physics_desc.EXCLUDE_PROPERTY)

# The loaded material table, the file and time stamp it came from, and the reason it could not be loaded
_materials: dict[str, dict[str, float]] = {}
_materials_source: tuple[Path, float] | None = None
_materials_error: str | None = None


def Materials() -> dict[str, dict[str, float]]:
	"""The physics material table for the open '.blend' file. An unsaved file, or a missing or unreadable table, gives no materials and sets an error."""
	# The panel asks for the table on every redraw, so it is reloaded only when the file found or its time stamp changes
	global _materials, _materials_source, _materials_error
	try:
		if not bpy.data.filepath:
			raise FileNotFoundError(f"Save the .blend file so that '{physics_desc.MATERIALS_FILE_NAME}' can be found.")
		blend_folder = Path(os.path.realpath(bpy.data.filepath)).parent
		path = physics_desc.FindMaterialsFile(blend_folder)
		if path is None:
			raise FileNotFoundError(f"No '{physics_desc.MATERIALS_FILE_NAME}' in '{blend_folder}' or its parent folders.")
		source = (path, path.stat().st_mtime)
		if source != _materials_source:
			_materials = physics_desc.LoadPhysicsMaterials(path)
			_materials_source = source
			_materials_error = None
	except Exception as error:
		_materials, _materials_source, _materials_error = {}, None, str(error)
	return _materials


def MaterialsPath() -> Path | None:
	"""The material table that 'Materials' loaded, or None when it has none."""
	return None if _materials_source is None else _materials_source[0]


# Blender retains string pointers, including from earlier redraws and tables, for the lifetime of the registered enums
_material_items_cache: dict[tuple, list[tuple[str, str, str, int]]] = {}


def MaterialItems(self, context) -> list[tuple[str, str, str, int]]:
	"""Enum items for the physics materials, numbered by their sorted position."""
	# Reuse each table's tuples and retain all previous strings while Blender can still reference them
	materials = Materials()
	key = tuple((name, values["density_kg_per_cubic_metre"], values["friction"], values["restitution"]) for name, values in sorted(materials.items()))
	if key not in _material_items_cache:
		_material_items_cache[key] = [
			(name, name, f"{density:g} kg/m³, friction {friction:g}, restitution {restitution:g}", index)
			for index, (name, density, friction, restitution) in enumerate(key)
		]
	return _material_items_cache[key]


def ShapeItems() -> list[tuple[str, str, str]]:
	"""Enum items for the Rigid Body collision shapes that have a runtime shape."""
	# 'physics_desc' holds the single list of supported shapes
	return [(shape, shape.replace("_", " ").title(), f"Rigid Body {shape} collision shape") for shape in physics_desc.PHYSICS_SHAPE_KINDS]


def ExclusionTargetItems() -> list[tuple[str, str, str]]:
	"""Enum items for the exclusion targets."""
	# 'physics_desc' holds the single list of valid targets
	return [(target, EXCLUSION_TARGET_LABELS[target], f"Remove the {EXCLUSION_TARGET_LABELS[target].lower()} surface inside the volume") for target in physics_desc.EXCLUSION_TARGETS]


def GetObjectMaterial(self) -> int:
	"""The object's 'physics_material' as an index into the material items, or -1 when it has none or an unknown one."""
	# An unmatched value leaves the drop-down blank, and the panel's check explains the problem
	names = sorted(Materials())
	value = self.get(physics_desc.MATERIAL_PROPERTY)
	return names.index(value) if value in names else -1


def SetObjectMaterial(self, value: int) -> None:
	"""Store the chosen material's name in the object's 'physics_material' property."""
	# The description reads the name as a string, not the enum's index
	self[physics_desc.MATERIAL_PROPERTY] = sorted(Materials())[value]


def GetNewMaterial(self) -> int:
	"""The stored new-collider material's current index, defaulting to the first material only before a selection has been stored."""
	# An explicit selection keeps its name across reloads, including when that name is no longer available
	if physics_desc.MATERIAL_PROPERTY in self:
		return GetObjectMaterial(self)
	return 0 if Materials() else -1


def GetObjectExclude(self) -> int:
	"""The object's 'exclude' property as an index into the exclusion targets, or -1 when it is missing or invalid."""
	# An unmatched value leaves the drop-down blank, and the panel's check explains the problem
	targets = list(physics_desc.EXCLUSION_TARGETS)
	value = self.get(physics_desc.EXCLUDE_PROPERTY)
	return targets.index(value) if value in targets else -1


def SetObjectExclude(self, value: int) -> None:
	"""Store the chosen target's name in the object's 'exclude' property."""
	# The description reads the name as a string, not the enum's index
	self[physics_desc.EXCLUDE_PROPERTY] = physics_desc.EXCLUSION_TARGETS[value]


def GetShellThickness(self) -> float:
	"""The collection's 'shell_thickness_mm', or 0 for a solid body."""
	# A non-numeric value shows as solid; the export reports it
	value = self.get(physics_desc.SHELL_THICKNESS_PROPERTY, 0.0)
	return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else 0.0


def SetShellThickness(self, value: float) -> None:
	"""Store a positive thickness as 'shell_thickness_mm', or remove the property for 0 so that the body is solid."""
	# A zero thickness is rejected, so a solid body must have no property at all
	if value > 0.0:
		self[physics_desc.SHELL_THICKNESS_PROPERTY] = float(value)
	elif physics_desc.SHELL_THICKNESS_PROPERTY in self.keys():
		del self[physics_desc.SHELL_THICKNESS_PROPERTY]


def PhysicsRole(obj: bpy.types.Object) -> str | None:
	"""The physics role that the object's name gives it ('collider', 'ragdoll' or 'exclusion'), or None for an ordinary object."""
	# Roles are decided by name prefix
	if obj.name.startswith(physics_desc.COLLISION_PREFIX):
		return "collider"
	if obj.name.startswith(physics_desc.RAGDOLL_PREFIX):
		return "ragdoll"
	if obj.name.startswith(physics_desc.EXCLUSION_PREFIX):
		return "exclusion"
	return None


def BaseName(name: str) -> str:
	"""The object name without a collider, ragdoll or exclusion prefix."""
	# All recognised roles must be removed when clearing physics or changing role
	for prefix in (physics_desc.COLLISION_PREFIX, physics_desc.RAGDOLL_PREFIX, physics_desc.EXCLUSION_PREFIX):
		if name.startswith(prefix):
			return name[len(prefix):]
	return name


def Describe(obj: bpy.types.Object) -> dict:
	"""Describe the object as an export will. Raises the description's error when the export would reject it."""
	# Ragdoll capsules use the collider description with their own prefix
	match PhysicsRole(obj):
		case "collider":
			return physics_desc.DescribePhysicsShape(obj, Materials())
		case "ragdoll":
			return physics_desc.DescribePhysicsShape(obj, Materials(), physics_desc.RAGDOLL_PREFIX)
		case "exclusion":
			return physics_desc.DescribeExclusionVolume(obj)
		case role:
			raise ValueError(f"Unhandled physics role '{role}'.")


def ShapeSummary(shape: dict) -> str:
	"""A one-line description of a described shape's kind and size."""
	# Each kind reports the size parameters that the runtime uses
	match shape["kind"]:
		case "sphere":
			return f"Sphere, radius {shape['radius']:g} m"
		case "box":
			return "Box, " + " x ".join(f"{value:g}" for value in shape["dimensions"]) + " m"
		case "capsule":
			return f"Capsule, radius {shape['radius']:g} m, length {shape['length']:g} m"
		case "cylinder":
			return f"Cylinder, radius {shape['radius']:g} m, length {shape['length']:g} m"
		case "convex_hull":
			return f"Convex hull, {len(shape['points'])} points"
		case kind:
			raise ValueError(f"Unhandled physics shape kind '{kind}'.")


def WrapText(text: str, width: int) -> list[str]:
	"""Split text into lines of about 'width' characters at word boundaries, because panel labels do not wrap."""
	# Fill each line with whole words
	lines: list[str] = []
	line = ""
	for word in text.split():
		if line and len(line) + 1 + len(word) > width:
			lines.append(line)
			line = word
		else:
			line = f"{line} {word}" if line else word
	if line:
		lines.append(line)
	return lines


def DrawMessage(layout: bpy.types.UILayout, text: str, icon: str) -> None:
	"""Draw a wrapped message with an icon on its first line."""
	# Later lines are indented to line up with the first line's text
	for index, line in enumerate(WrapText(text, 48)):
		layout.label(text=line, icon=icon if index == 0 else "BLANK1")


def SelectedMeshes(context: bpy.types.Context) -> list[bpy.types.Object]:
	"""The selected mesh objects, which the panel's buttons act on."""
	# Other object types cannot be physics shapes
	return [obj for obj in context.selected_objects if obj.type == "MESH"]


def ObjectModeMeshesSelected(context: bpy.types.Context) -> bool:
	"""True when meshes are selected in Object Mode, where operators may change mesh data and object transforms."""
	# In Edit Mode the live edit mesh replaces obj.data when the mode ends, discarding or displacing changes made to the stored mesh
	return context.mode == "OBJECT" and bool(SelectedMeshes(context))


def ObjectOverride(context: bpy.types.Context, obj: bpy.types.Object):
	"""A context override that makes 'obj' the only selected and active object, for operators that act on the selection."""
	# Rigid Body operators act on the selection, so limit them to one object
	return context.temp_override(object=obj, active_object=obj, selected_objects=[obj], selected_editable_objects=[obj])


def EnsureRigidBody(context: bpy.types.Context, obj: bpy.types.Object, collision_shape: str) -> None:
	"""Give the object Rigid Body settings with the given collision shape, adding them if it has none."""
	# Passive bodies stay still when the timeline plays. Only the collision shape is described, not the body type or mass.
	if obj.rigid_body is None:
		with ObjectOverride(context, obj):
			bpy.ops.rigidbody.object_add(type="PASSIVE")
	obj.rigid_body.collision_shape = collision_shape


def CentreOriginOnBounds(obj: bpy.types.Object) -> bool:
	"""Centre the mesh origin without moving its geometry or children in world space. Returns false for shared mesh data."""
	# Moving shared mesh data would move every other object that uses it, so the author must fix those
	if obj.data.users > 1:
		return False

	# Move the vertices against the offset and the object along it, so that the mesh stays where it was
	child_transforms = [(child, child.matrix_world.copy()) for child in obj.children]
	centre = sum((Vector(corner) for corner in obj.bound_box), Vector()) / 8.0
	obj.data.transform(Matrix.Translation(-centre))
	obj.matrix_world = obj.matrix_world @ Matrix.Translation(centre)
	for child, matrix_world in child_transforms:
		child.matrix_world = matrix_world
	obj.data.update()
	return True


def ApplyRole(operator: bpy.types.Operator, context: bpy.types.Context, prefix: str, properties: dict[str, str]) -> None:
	"""Give every selected mesh the current shape, the given role properties and the role's name prefix."""
	# Each mesh gets the chosen shape, and loses any properties of other roles that the description would reject
	shape = context.window_manager.rylogic_physics.shape
	for obj in SelectedMeshes(context):
		EnsureRigidBody(context, obj, shape)
		for key in ROLE_PROPERTIES:
			if key in obj.keys() and key not in properties:
				del obj[key]
		for key, value in properties.items():
			obj[key] = value
		obj.name = prefix + BaseName(obj.name)

		# Primitive shapes are centred on the object origin, so move the origin there
		if shape != "CONVEX_HULL" and not CentreOriginOnBounds(obj):
			operator.report({"WARNING"}, f"'{obj.name}' shares its mesh data, so its origin was not centred.")


class RYLOGIC_OT_make_collider(bpy.types.Operator):
	"""Make the selected meshes collision proxies with the chosen shape and material"""
	bl_idname = "rylogic.make_collider"
	bl_label = "Make Collider"
	bl_options = {"REGISTER", "UNDO"}

	@classmethod
	def poll(cls, context):
		# A collider needs a mesh and a material to be made of
		return ObjectModeMeshesSelected(context) and bool(Materials())

	def execute(self, context):
		# Refuse a removed or unavailable selection before changing any selected mesh
		material = context.window_manager.rylogic_physics.material
		if material not in Materials():
			self.report({"ERROR"}, "Choose a physics material from the current material table.")
			return {"CANCELLED"}

		# Apply the collider conventions to every selected mesh
		ApplyRole(self, context, physics_desc.COLLISION_PREFIX, {physics_desc.MATERIAL_PROPERTY: material})
		return {"FINISHED"}


class RYLOGIC_OT_make_exclusion(bpy.types.Operator):
	"""Make the selected meshes exclusion volumes that remove the chosen surface"""
	bl_idname = "rylogic.make_exclusion"
	bl_label = "Make Exclusion Volume"
	bl_options = {"REGISTER", "UNDO"}

	@classmethod
	def poll(cls, context):
		# An exclusion volume needs a mesh
		return ObjectModeMeshesSelected(context)

	def execute(self, context):
		# There is no cylinder exclusion shape, so refuse it here rather than at export
		settings = context.window_manager.rylogic_physics
		if settings.shape == "CYLINDER":
			self.report({"ERROR"}, "Exclusion volumes cannot be cylinders; use a convex hull instead.")
			return {"CANCELLED"}

		# Apply the exclusion conventions to every selected mesh
		ApplyRole(self, context, physics_desc.EXCLUSION_PREFIX, {physics_desc.EXCLUDE_PROPERTY: settings.exclude})
		return {"FINISHED"}


class RYLOGIC_OT_clear_physics(bpy.types.Operator):
	"""Remove the physics settings from the selected meshes, making them ordinary objects again"""
	bl_idname = "rylogic.clear_physics"
	bl_label = "Clear Physics"
	bl_options = {"REGISTER", "UNDO"}

	@classmethod
	def poll(cls, context):
		# Only meshes carry physics settings
		return ObjectModeMeshesSelected(context)

	def execute(self, context):
		# Remove the Rigid Body, the role properties and the role prefix
		for obj in SelectedMeshes(context):
			if obj.rigid_body is not None:
				with ObjectOverride(context, obj):
					bpy.ops.rigidbody.object_remove()
			for key in ROLE_PROPERTIES:
				if key in obj.keys():
					del obj[key]
			obj.name = BaseName(obj.name)
		return {"FINISHED"}


class RYLOGIC_OT_check_physics(bpy.types.Operator):
	"""Check the active physics mesh using the exporter's validation and report its current shape or error."""
	bl_idname = "rylogic.check_physics"
	bl_label = "Check Physics"

	@classmethod
	def poll(cls, context):
		"""Only physics meshes have an export description to check."""
		# Ordinary objects have no physics role to validate
		obj = context.active_object
		return obj is not None and obj.type == "MESH" and PhysicsRole(obj) is not None

	def execute(self, context):
		"""Report the current export verdict without storing a result that geometry edits could invalidate."""
		# Export reads the stored mesh, so include unsaved Edit Mode geometry in this explicit check
		obj = context.active_object
		if obj.mode == "EDIT":
			obj.update_from_editmode()

		# Validation is explicit because hull construction is too expensive for panel redraw
		try:
			summary = ShapeSummary(Describe(obj))
		except ValueError as error:
			self.report({"ERROR"}, str(error))
			return {"CANCELLED"}
		self.report({"INFO"}, summary)
		return {"FINISHED"}


class RylogicPhysicsSettings(bpy.types.PropertyGroup):
	"""The shape, material and exclusion target that the panel's buttons apply to the selected meshes."""
	shape: bpy.props.EnumProperty(name="Shape", description="Collision shape for new colliders and exclusion volumes", items=ShapeItems())
	material: bpy.props.EnumProperty(name="Material", description="Physics material for new colliders, from the nearest physics-materials.json", items=MaterialItems, get=GetNewMaterial, set=SetObjectMaterial)
	exclude: bpy.props.EnumProperty(name="Removes", description="Surface that new exclusion volumes remove", items=ExclusionTargetItems())


class RYLOGIC_PT_physics(bpy.types.Panel):
	"""Sidebar panel for making and checking physics objects."""
	bl_label = "Rylogic Physics"
	bl_space_type = "VIEW_3D"
	bl_region_type = "UI"
	bl_category = "Rylogic"

	def draw(self, context):
		# Show the material table, or the problem with it first, because every collider depends on it
		layout = self.layout
		Materials()
		if _materials_error is not None:
			DrawMessage(layout, _materials_error, "ERROR")
		else:
			DrawMessage(layout, f"Materials: {MaterialsPath()}", "INFO")

		# The active mesh's role, settings and export check
		obj = context.active_object
		if obj is not None and obj.type == "MESH":
			self.DrawObject(layout, obj)

		# The collections that hold the active object, with the body's shell thickness
		if obj is not None:
			for collection in obj.users_collection:
				if collection is not context.scene.collection:
					box = layout.box()
					box.label(text=collection.name, icon="OUTLINER_COLLECTION")
					box.prop(collection, "rylogic_shell_thickness_mm")

		# The choices and buttons that convert the selected meshes
		settings = context.window_manager.rylogic_physics
		box = layout.box()
		box.label(text="Selected meshes", icon="RESTRICT_SELECT_OFF")
		box.prop(settings, "shape")
		box.prop(settings, "material")
		box.operator(RYLOGIC_OT_make_collider.bl_idname, icon="MESH_ICOSPHERE")
		box.prop(settings, "exclude")
		box.operator(RYLOGIC_OT_make_exclusion.bl_idname, icon="MOD_BOOLEAN")
		box.operator(RYLOGIC_OT_clear_physics.bl_idname, icon="X")

	def DrawObject(self, layout: bpy.types.UILayout, obj: bpy.types.Object) -> None:
		"""Draw the active mesh's physics role, editable settings and explicit export check."""
		# An ordinary object has nothing to edit or check
		box = layout.box()
		role = PhysicsRole(obj)
		if role is None:
			box.label(text=f"{obj.name}: not a physics object", icon="OBJECT_DATA")
			return

		# Edit the described settings; ragdoll capsules come from the procedural animation add-on but take a material like colliders
		box.label(text=f"{obj.name}: {role}", icon="PHYSICS")
		if obj.rigid_body is not None:
			box.prop(obj.rigid_body, "collision_shape", text="Shape")
		if role == "exclusion":
			box.prop(obj, "rylogic_exclude")
		else:
			box.prop(obj, "rylogic_physics_material")

		# Keep hull construction out of redraw; each explicit check uses the current geometry and settings
		box.operator(RYLOGIC_OT_check_physics.bl_idname, icon="CHECKMARK")


CLASSES = (RylogicPhysicsSettings, RYLOGIC_OT_make_collider, RYLOGIC_OT_make_exclusion, RYLOGIC_OT_clear_physics, RYLOGIC_OT_check_physics, RYLOGIC_PT_physics)


def register():
	"""Register the panel, its operators and the properties that edit the described custom properties."""
	# The object and collection properties are views over the raw custom properties, so the stored data stays what exporters read
	for cls in CLASSES:
		bpy.utils.register_class(cls)
	bpy.types.WindowManager.rylogic_physics = bpy.props.PointerProperty(type=RylogicPhysicsSettings)
	bpy.types.Object.rylogic_physics_material = bpy.props.EnumProperty(name="Material", description="Physics material, from the nearest physics-materials.json", items=MaterialItems, get=GetObjectMaterial, set=SetObjectMaterial)
	bpy.types.Object.rylogic_exclude = bpy.props.EnumProperty(name="Removes", description="Surface that this exclusion volume removes", items=ExclusionTargetItems(), get=GetObjectExclude, set=SetObjectExclude)
	bpy.types.Collection.rylogic_shell_thickness_mm = bpy.props.FloatProperty(name="Shell thickness (mm)", description="Thickness of a hollow body's skin; 0 makes the body solid", min=0.0, soft_max=50.0, precision=3, get=GetShellThickness, set=SetShellThickness)


def unregister():
	"""Remove everything that 'register' added."""
	# Remove the properties before the classes that they refer to
	del bpy.types.Collection.rylogic_shell_thickness_mm
	del bpy.types.Object.rylogic_exclude
	del bpy.types.Object.rylogic_physics_material
	del bpy.types.WindowManager.rylogic_physics
	for cls in reversed(CLASSES):
		bpy.utils.unregister_class(cls)
