"""GUI elements for this workbench."""

from __future__ import annotations

import os
from pathlib import Path

import FreeCADGui as fcgui
import FreeCAD as fc
import Part as part

from PySide import QtGui
from freecad.cross.placement_utils import get_obj_to_subobj_diff  # FreeCAD's PySide!

from .freecad_utils import DO, copy_obj_geometry, is_container, is_part, make_group, warn
from .freecad_utils import is_link as is_fclink
from .freecadgui_utils import createBoundBox
from .gui_utils import tr
from .wb_utils import UI_PATH, find_link_real_in_obj_parents, get_parent_link_of_obj
from .wb_utils import get_workbench_param
from .wb_utils import is_link, is_joint, is_robot
from . import wb_globals


def get_ros_workspace(old_ros_workspace: [Path | str] = '') -> Path:
    return WbSettingsGetter().get_ros_workspace(old_ros_workspace)


def _warn_if_not_workspace(path: [Path | str], gui: bool = True) -> None:
    p = Path(path)
    if not (p / 'install/setup.bash').exists():
        warn(tr('{0} does not appear to be a valid ROS workspace').format(path), gui)


def _warn_if_not_vhacd_ok(path: [Path | str], gui: bool = True) -> None:
    p = Path(path)
    if not p.exists():
        warn(tr('{0} does not exist').format(path), gui)
    elif not p.is_file():
        warn(tr('{0} is not a file').format(path), gui)
    elif not os.access(p, os.X_OK):
        warn(tr('{0} is not executable').format(path), gui)


def _get_vhacd_path(self, old_vhacd_path: Path = Path()) -> Path:
    """Get/Guess the path to the V-HACD executable."""
    vhacd_path_settings = get_workbench_param(wb_globals.PREF_VHACD_PATH, '')
    if vhacd_path_settings != '':
        return Path(vhacd_path_settings)
    if old_vhacd_path.samefile(Path()):
        # Empty path.
        return guess_vhacd_path()
    return old_vhacd_path


def guess_vhacd_path() -> Path:
    """Guess and return the path to the V-HACD executable.

    Return an empty path if not found.

    """
    candidate_dirs: list[str] = os.get_exec_path()
    candidate_exec: list[str] = [
            'TestVHACD',
            'TestVHACD.exe',
            'v-hacd',
            'v-hacd.exe',
            'vhacd',
            'vhacd.exe',
    ]
    for dir in candidate_dirs:
        for exec in candidate_exec:
            path = Path(dir) / exec
            if path.exists():
                return path
    return Path()


def createBoundObjects(createBoundFunc = createBoundBox):
    """Crete bounding object(s) based on creation function parameter.

    If you selected a link, an object based on Real element will be created.

    """
    selEx = fcgui.Selection.getSelectionEx()
    objs  = [selobj.Object for selobj in selEx]
    doc = fc.activeDocument()

    def createBound(obj: fc.DocumentObject):
        bound = createBoundFunc(obj)
        return bound


    def make_bound_obj_wrapper(
            boundObj: DO,
            obj_to_subobj_middle_wrap_diff: fc.Placement,
            wrapperName: str,
            wrapperPlacement: fc.Placement,
    ) -> tuple[fc.DocumentObject, fc.DocumentObject]:
        """ Wrapper is needed for move bound object in correct placement.
        After bound obj is binded to link a collision link to this wrapper will be created with it`s own placement.
        in other words - wrapper placement will be changed but bound object placement not"""
        boundObjWrapper = fc.ActiveDocument.addObject("App::Part", wrapperName)
        boundObj.Placement = obj_to_subobj_middle_wrap_diff * boundObj.Placement
        boundObjWrapper.Group = [boundObj]
        boundObjWrapper.Placement = wrapperPlacement
        boundObjWrapper.Visibility = False

        collisions_group = boundObj.Document.getObject('Collisions')
        if is_container(collisions_group):
            collisions_group.addObject(boundObjWrapper)
        else:
            collisions_group = make_group(doc, 'Collisions', visible=False)
            collisions_group.addObject(boundObjWrapper)

        return boundObjWrapper, boundObj


    if len(objs) >= 1:
        bound_func_labels = {
            'createBoundBox': tr('Create collision box from bounding box'),
            'createBoundXAlignedCylinder': tr('Create collision cylinder from bounding box'),
            'createBoundYAlignedCylinder': tr('Create collision cylinder from bounding box'),
            'createBoundZAlignedCylinder': tr('Create collision cylinder from bounding box'),
            'createBoundSphere': tr('Create collision sphere from bounding box'),
            'createCollisionCopyObj': tr('Create collision as copy of object'),
        }
        doc.openTransaction(
            bound_func_labels.get(
                createBoundFunc.__name__,
                tr('Create collision from bounding box'),
            ),
        )

        # convert robot to links
        for obj in objs: 
            if is_robot(obj):
                robot_links = obj.Proxy.get_links()
                objs = objs + robot_links

        # filter unique
        unique_objs = list({obj.Name: obj for obj in objs}.values())
        objs = unique_objs

        for obj in objs:
            if is_joint(obj) or is_robot(obj):
                continue

            robotLink = False
            is_selected_robot_link = False
            if is_link(obj):
                if obj.Real:
                    robotLink = obj
                    # get deepest linked object
                    obj = obj.Real[0].getLinkedObject(True)
                    is_selected_robot_link = True
                else:
                    warn(tr("Can`t create collision for link: {0}. Add Real element to link first!\n").format(obj.Label), True)
                    continue
            else:
                robotLink = get_parent_link_of_obj(obj)

            obj_to_subobj_middle_wrap_diff = fc.Placement()

            if robotLink:
                real_of_link = find_link_real_in_obj_parents(obj, robotLink)

                if real_of_link:
                    obj_to_subobj_middle_wrap_diff = get_obj_to_subobj_diff(real_of_link, obj, with_leaf_el = False)
                else:
                    real_of_link = robotLink.Real[0].getLinkedObject(True)
            else:
                warn(tr("Can`t find parent robot link of object: {0}. Add object to robot link as Real element first!\n").format(obj.Label), True)
                continue

            collision_source_obj = obj.Document.addObject("Part::Feature", "col_" + obj.Name)
            collision_source_obj = copy_obj_geometry(obj, collision_source_obj)

            # zeroing placement if selected outer part or link (real, col, vis) or robot link as source of collision
            # because collision will be wrapped by link to part with it own placement
            if is_selected_robot_link \
            or (is_part(obj) and real_of_link.Name == obj.Name) \
            or (is_fclink(obj) and real_of_link.Name == obj.getLinkedObject(True).Name):
                collision_source_obj.Placement = fc.Placement()
                obj_to_subobj_middle_wrap_diff = fc.Placement()

            bound = createBound(collision_source_obj)
            collision_source_obj.Document.removeObject(collision_source_obj.Name)
            
            if bound:
                boundWrapper, bound = make_bound_obj_wrapper(
                    bound,
                    obj_to_subobj_middle_wrap_diff,
                    wrapperName = "col__" + robotLink.Label + '__' + bound.Label,
                    wrapperPlacement = robotLink.Placement,
                )
                robotLink.Collision = robotLink.Collision + [boundWrapper]
            else:
                warn(tr('Can not create collision for object - {0}({1}). Maybe it does not contain any body.').format(obj.Label, obj.Name))

        doc.commitTransaction()
        doc.recompute()
    else:
        fc.Console.PrintMessage("Select an object !"+"\n")


class WbSettingsGetter:
    """A class to get the settings for this workbench.

    The settings are stored in the class's attributes
    `ros_workspace` and `vhacd_path`.

    """

    def __init__(
        self,
        old_ros_workspace: [Path | str] = '',
        old_vhacd_path: [Path | str] = '',
    ):
        self._old_ros_workspace = Path(old_ros_workspace)
        self._old_vhacd_path = Path(old_vhacd_path)
        self.ros_workspace = self._old_ros_workspace
        self.vhacd_path = _get_vhacd_path(self, self._old_vhacd_path)
        self.overcross_token = get_workbench_param(wb_globals.PREF_OVERCROSS_TOKEN, '')
        self.align_z_axis_lcs = get_workbench_param(wb_globals.PREF_ALIGN_Z_AXIS_LCS, True)

    def get_settings(
        self,
        get_ros_workspace: bool = True,
        get_vhacd_path: bool = True,
        get_overcross_token: bool = True,
        get_align_z_axis_lcs: bool = True,
    ) -> bool:
        """Get the settings for this workbench.

        Return True if the settings' dialog was confirmed.

        """
        self.form = fcgui.PySideUic.loadUi(
            str(UI_PATH / 'wb_settings.ui'),
            self,
        )

        if not get_ros_workspace:
            self.form.widget_ros_workspace.hide()
        if not get_vhacd_path:
            self.form.widget_vhacd_path.hide()
        if not get_overcross_token:
            self.form.widget_overcross_token.hide()
        if not get_align_z_axis_lcs:
            self.form.widget_align_z_axis_lcs.hide()
        self.form.adjustSize()

        self.form.lineedit_workspace.setText(str(self.ros_workspace))
        self.form.button_browse_workspace.clicked.connect(
                self.on_button_browse_workspace,
        )

        self.form.lineedit_vhacd_path.setText(str(self.vhacd_path))
        self.form.button_browse_vhacd_path.clicked.connect(
                self.on_button_browse_vhacd_path,
        )

        self.form.lineedit_overcross_token.setText(str(self.overcross_token))

        self.form.checkbox_align_z_axis_lcs.setChecked(self.align_z_axis_lcs)

        self.form.button_box.accepted.connect(self.on_ok)
        self.form.button_box.rejected.connect(self.on_cancel)

        if hasattr(self.form, 'button_check_dependencies'):
            self.form.button_check_dependencies.clicked.connect(
                self.on_button_check_dependencies,
            )
        
        # Hook for subclasses to add extra connections before exec_()
        self._on_form_loaded()

        if self.form.exec_():
            return True
        # Implementation note: need to close to avoid a segfault when exiting
        # FreeCAD.
        self.form.close()
        return False
    
    def _on_form_loaded(self):
        """Hook method called after form is loaded but before exec_().
        
        Override this in subclasses to add extra UI elements or connections.
        """
        pass

    def get_ros_workspace(
        self,
        old_ros_workspace: [Path | str] = Path(),
    ) -> Path:
        """Open the dialog to get the ROS workspace."""
        self._old_ros_workspace = Path(old_ros_workspace)
        if self.get_settings(get_ros_workspace=True, get_vhacd_path=False, get_overcross_token=False):
            return self.ros_workspace
        return self._old_ros_workspace

    def get_vhacd_path(
        self,
        old_vhacd_path: [Path | str] = Path(),
    ) -> Path:
        """Open the dialog to get the path to the V-HACD executable."""
        self._old_vhacd_path = Path(old_vhacd_path)
        if self.get_settings(get_ros_workspace=False, get_vhacd_path=True):
            return self.vhacd_path
        return self._old_vhacd_path

    def on_button_check_dependencies(self):
        """Open the interactive dependencies check/install dialog.

        The dialog only lists the packages; installation starts when the user
        clicks the "Install missing" button.
        """
        from .ui.dependencies_dialog import open_dependencies_dialog
        open_dependencies_dialog(parent=self.form, auto_install=False)

    def on_button_browse_workspace(self):
        path = QtGui.QFileDialog.getExistingDirectory(
                fcgui.getMainWindow(),
                'Select the root of your workspace',
                str(self.ros_workspace),
        )
        if path:
            _warn_if_not_workspace(path, True)
            self.form.lineedit_workspace.setText(path)

    def on_button_browse_vhacd_path(self):
        path = QtGui.QFileDialog.getOpenFileName(
                fcgui.getMainWindow(),
                'Select the V-HACD executable',
                str(self.vhacd_path),
        )[0]
        if path:
            _warn_if_not_vhacd_ok(path, True)
            self.form.lineedit_vhacd_path.setText(path)

    def on_ok(self):
        if self.form.widget_ros_workspace.isVisible():
            workspace_path = Path(self.form.lineedit_workspace.text())
            _warn_if_not_workspace(workspace_path, True)
            self.ros_workspace = workspace_path

        if self.form.widget_vhacd_path.isVisible():
            vhacd_path = Path(self.form.lineedit_vhacd_path.text())
            if not vhacd_path.exists():
                _warn_if_not_vhacd_ok(vhacd_path, True)
            self.vhacd_path = vhacd_path

        self.overcross_token = self.form.lineedit_overcross_token.text()

        self.align_z_axis_lcs = bool(self.form.checkbox_align_z_axis_lcs.isChecked())

    def on_cancel(self):
        if hasattr(self, '_old_ros_workspace'):
            self.ros_workspace = self._old_ros_workspace
        else:
            self.ros_workspace = Path()
        if hasattr(self, '_old_vhacd_path'):
            self.vhacd_path = self._old_vhacd_path
        else:
            self.vhacd_path = Path()
