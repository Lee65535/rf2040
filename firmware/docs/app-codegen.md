# Compare two firmware apps

Use `--app-pair` to check whether a change affected the compiled timing paths
for one carrier and clock ratio. Choose a known-good app revision as the
baseline. Both revisions need the carrier definitions introduced with the
carrier-specific builds. For the separate `RF2040_CODEGEN_BASE` check, `tools/codegen_baseline.sh`
builds the demos from the `1.0.0` tag by default.

Run `./build.sh 1.0.0` from each revision's `firmware/` directory for the
default r25 build. Use fresh, separate `RF2040_BUILD_ROOT` directories and the same
toolchain, SDK paths and options. Keep the CMake caches, compile commands
and objects. A UF2 alone cannot be compared.

From the candidate's `firmware/`, set `BASE` and `CURRENT` to the two build
roots. For one pair, run

```sh
python3 tools/check_codegen_identity.py --app-pair \
    "$BASE/build-1.0.0-r25" "$CURRENT/build-1.0.0-r25"
```

For r10 alone, build each revision with `RF2040_RATIOS=10 ./build.sh 1.0.0`
and use `build-1.0.0-r10` in both paths. To compare both ratios, build each
revision with `RF2040_RATIOS="25 10" ./build.sh 1.0.0`, then run

```sh
for target in 1.0.0-r10 1.0.0-r25; do
    python3 tools/check_codegen_identity.py --app-pair \
        "$BASE/build-$target" "$CURRENT/build-$target" || exit $?
done
```

The gate reads the app, carrier and ratio definitions from each source's
compile command. It checks every baseline SRAM function and the named
[`fn` and `moved` roots](../tools/codegen_roots.txt), which must already be
in SRAM in both apps. New SRAM functions also fail. It follows baseline
relocations through firmware code and data and compares flags on the
objects reached, with no demo exceptions. Add `-v` to see each match.

Exit 0 means the compared objects' timing paths match. Exit 1 reports
differences or missing inputs. Exit 2 reports setup errors such as a
target mismatch. Inspect a difference before changing the baseline. This
check excludes SDK and compiler runtime code, linker placement and veneers,
and paths reached only through runtime dispatch. It cannot establish cycle
counts or on-board RF timing. Continue to check the linked image with
`build.sh` and measure timing on each board.

Run the positive and negative controls with Arm GCC and objdump installed
using `python3 -B tests/host/test_codegen_identity.py`.
