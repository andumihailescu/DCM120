# Superseded handwritten UDS draft

These two unfinished source files were archived unchanged on 2026-11-19.
They were never added to the production CMake source list. They are not built
or used by the firmware or maintained tests.

The owner requested reuse of an established library. The current implementation
is [UdsDiagnosticServer](../../../src/app/uds_diagnostic_server.cpp), backed by
the [pinned upstream library](../../../third_party/iso14229/README.md).
The old draft's post-transmission session commit, five-second S3 and paused
S3 behavior do not describe the current integration.
