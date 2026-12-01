"""Entry point: python -m surface_editor [file.3dm]"""

import sys

from vtkmodules.vtkCommonCore import vtkLogger, vtkObject

# VTK warnings (e.g. "Resetting view-up since view plane normal is parallel"
# when the camera looks straight down) are harmless and only clutter the
# terminal: turn off both VTK's warning output and its logger on stderr.
vtkObject.GlobalWarningDisplayOff()
vtkLogger.SetStderrVerbosity(vtkLogger.VERBOSITY_OFF)

if "--ai" in sys.argv:
    sys.argv.remove("--ai")
    from .ai_app import main
else:
    from .editor import main

main()
