
import FreeCAD as fc
import FreeCADGui as fcgui

from PySide import QtGui  # FreeCAD's PySide!

from ..freecad_utils import warn
from ..gui_utils import tr
from ..ros.utils import is_ros_found
try:
    from ..robot_from_urdf import robot_from_urdf_path
    imports_ok = True
except ImportError as e:
    # Reported when the workbench is activated, not at FreeCAD start-up.
    from ..deferred_messages import add_message
    add_message(str(e) + tr('. Robot from URDF tool is disabled.'))
    imports_ok = False


class _UrdfImportCommand:
    def GetResources(self):
        return {
            'Pixmap': 'robot_from_urdf.svg',
            'MenuText': tr('Import a URDF or xacro file'),
            'ToolTip': tr('Import a URDF or xacro file'),
        }

    def Activated(self):
        doc = fc.activeDocument()
        dialog = QtGui.QFileDialog(
            fcgui.getMainWindow(),
            tr('Select URDF/xacro file to import part from'),
        )
        # set option "DontUseNativeDialog"=True, as native Filedialog shows
        # misbehavior on Ubuntu 18.04. It works case sensitively, what is not wanted...
        dialog.setNameFilter(
            tr('Supported Formats *.urdf *.xacro;;All files (*.*)'),
        )
        if dialog.exec_():
            if not doc:
                doc = fc.newDocument()
            urdf_filename = str(dialog.selectedFiles()[0])
            robot_from_urdf_path(
                fc.activeDocument(),
                urdf_filename,
                remove_solid_splitter = True,
            )
            fcgui.SendMsgToActiveView('ViewFit')


    def IsActive(self):
        return imports_ok


fcgui.addCommand('UrdfImport', _UrdfImportCommand())
