#pragma once

#if defined _WIN32 || defined __CYGWIN__
#  define WorkspaceRobogamiController_DLLIMPORT __declspec(dllimport)
#  define WorkspaceRobogamiController_DLLEXPORT __declspec(dllexport)
#  define WorkspaceRobogamiController_DLLLOCAL
#else
// On Linux, for GCC >= 4, tag symbols using GCC extension.
#  if __GNUC__ >= 4
#    define WorkspaceRobogamiController_DLLIMPORT __attribute__((visibility("default")))
#    define WorkspaceRobogamiController_DLLEXPORT __attribute__((visibility("default")))
#    define WorkspaceRobogamiController_DLLLOCAL __attribute__((visibility("hidden")))
#  else
// Otherwise (GCC < 4 or another compiler is used), export everything.
#    define WorkspaceRobogamiController_DLLIMPORT
#    define WorkspaceRobogamiController_DLLEXPORT
#    define WorkspaceRobogamiController_DLLLOCAL
#  endif // __GNUC__ >= 4
#endif // defined _WIN32 || defined __CYGWIN__

#ifdef WorkspaceRobogamiController_STATIC
// If one is using the library statically, get rid of
// extra information.
#  define WorkspaceRobogamiController_DLLAPI
#  define WorkspaceRobogamiController_LOCAL
#else
// Depending on whether one is building or using the
// library define DLLAPI to import or export.
#  ifdef WorkspaceRobogamiController_EXPORTS
#    define WorkspaceRobogamiController_DLLAPI WorkspaceRobogamiController_DLLEXPORT
#  else
#    define WorkspaceRobogamiController_DLLAPI WorkspaceRobogamiController_DLLIMPORT
#  endif // WorkspaceRobogamiController_EXPORTS
#  define WorkspaceRobogamiController_LOCAL WorkspaceRobogamiController_DLLLOCAL
#endif // WorkspaceRobogamiController_STATIC
