# F10-A1 dependency evidence

This directory contains the dependency files and binary-analysis extracts that were available from the F02/F03-A build archive for the same candidate firmware and PlatformIO environment.

- `pcnt_idf.h` and `pcnt_ll.h` are the installed legacy API/low-level headers captured from the actual framework package.
- `Esp32PcntEncoder.*` is the legacy library source that was present in the build graph.
- `build_dependencies/` contains the actual compiler include dependency records for the candidate build.
- `pcnt_driver_disassembly.txt` is the PCNT-related disassembly extracted from the candidate ELF; it is evidence about the linked precompiled implementation, not a substitute source file.
- `pcnt_driver_symbols.txt` records the linked PCNT symbols.

The installed framework did not provide the legacy `pcnt.c` source. The exact `libdriver.a:pcnt.c.obj` member was inspected during the audit, but the object itself was not retained in the available archive. Its archive/member SHA256 values remain in the parent `dependency_evidence.json`; no other ESP-IDF version is substituted here.

This evidence is read-only audit material. It does not indicate that a trusted PCNT accumulator has been implemented or that hardware behavior has been verified.
