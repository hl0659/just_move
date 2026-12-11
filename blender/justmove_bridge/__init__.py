# SPDX-License-Identifier: GPL-3.0-or-later
"""Just Move bridge: lets the `jm` core animate the rigs in this Blender file.

Thin on purpose. The add-on describes rigs, applies clips, renders previews,
measures the mesh and snapshots actions. All motion logic lives in the core."""
bl_info = {
    "name": "Just Move Bridge",
    "author": "Just Move contributors",
    "version": (0, 1, 0),
    "blender": (4, 2, 0),
    "location": "3D Viewport > Sidebar > Just Move",
    "description": "Socket bridge so an LLM (through the jm core) can animate any rig",
    "category": "Animation",
}

import bpy

from . import rig, apply, render, measure, snapshot, server  # noqa: F401


class JM_OT_start(bpy.types.Operator):
    bl_idname = "justmove.start"
    bl_label = "Start bridge"
    bl_description = "Listen on 127.0.0.1 for the jm core"

    def execute(self, context):
        try:
            port = server.start_ui_server()
        except OSError as e:
            self.report({'ERROR'}, f"Could not start the bridge: {e}")
            return {'CANCELLED'}
        self.report({'INFO'}, f"Just Move bridge listening on 127.0.0.1:{port}")
        return {'FINISHED'}


class JM_OT_stop(bpy.types.Operator):
    bl_idname = "justmove.stop"
    bl_label = "Stop bridge"

    def execute(self, context):
        server.stop_ui_server()
        return {'FINISHED'}


class JM_OT_undo(bpy.types.Operator):
    bl_idname = "justmove.restore"
    bl_label = "Undo last Just Move apply"
    bl_description = "Restore the action and pose saved before the last applied clip"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        try:
            res = snapshot.restore(rig.get_armature())
        except ValueError as e:
            self.report({'ERROR'}, str(e))
            return {'CANCELLED'}
        self.report({'INFO'}, f"Restored snapshot {res['restored']}")
        return {'FINISHED'}


class JM_OT_preview_video(bpy.types.Operator):
    bl_idname = "justmove.preview_video"
    bl_label = "Render MP4 preview"
    bl_description = ("Render the scene's frame range of the active armature to an MP4 (clay, fixed framing, "
                      "views side by side) next to the .blend file. Blender is busy until it finishes")

    facing: bpy.props.EnumProperty(name="Character faces", items=[("-Y", "-Y", "Blender's front view shows the face"),
                                                                ("+Y", "+Y", "Blender's back view shows the face")],
                                   default="-Y")
    size: bpy.props.IntProperty(name="Size", default=384, min=128, max=1024)

    def execute(self, context):
        import os
        try:
            arm = rig.get_armature(None)
            base = bpy.path.abspath("//") if bpy.data.filepath else None
            name = (bpy.path.display_name_from_filepath(bpy.data.filepath) if bpy.data.filepath else "untitled") + "_jm_preview.mp4"
            out = os.path.join(base, name) if base else None
            res = render.render_video(arm, size=self.size, facing=self.facing, out_path=out)
        except Exception as e:  # noqa: BLE001 - shown to the user
            self.report({'ERROR'}, f"Preview failed: {e}")
            return {'CANCELLED'}
        self.report({'INFO'}, f"Wrote {res['path']} ({res['frames']} frames, {res['seconds']} s)")
        return {'FINISHED'}


class JM_PT_panel(bpy.types.Panel):
    bl_label = "Just Move"
    bl_idname = "JM_PT_panel"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "Just Move"

    def draw(self, context):
        col = self.layout.column()
        if server.is_running():
            col.label(text=f"Listening on 127.0.0.1:{server._server.port}", icon='CHECKMARK')
            col.operator("justmove.stop", icon='PAUSE')
        else:
            col.operator("justmove.start", icon='PLAY')
        col.operator("justmove.restore", icon='LOOP_BACK')
        col.operator("justmove.preview_video", icon='FILE_MOVIE')


_classes = (JM_OT_start, JM_OT_stop, JM_OT_undo, JM_OT_preview_video, JM_PT_panel)


def register():
    for c in _classes:
        bpy.utils.register_class(c)


def unregister():
    server.stop_ui_server()
    for c in reversed(_classes):
        bpy.utils.unregister_class(c)
