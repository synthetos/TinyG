# Firmware warning baseline

From the checkout root, run `tools/warnings/run.sh` with Docker. The CI
`warnings` job uses the same command. It builds on the pinned AVR image
and runs the checks with the checkout mounted read-only.

* AVR GCC uses the Makefile lint loop with `-Wall -Wextra` for the normal
  firmware. The build job still runs its separate PSTR format checks.
* cppcheck 2.13.0 uses the same Makefile source list, the AVR 8-bit platform
  and the ATxmega192A3 defines. This is static analysis of one configuration.
  The baseline records existing diagnostics without judging their validity.

The starting point is 8a185ec3. Each line allows one occurrence matching
the tool, path, diagnostic (including rule) and stripped source line.
Line and column shifts are harmless. Changing the flagged code may require
review. A duplicate beyond the recorded count fails even if another warning
disappeared. CI prints new diagnostics with locations and also fails on tool
errors. Removing a warning passes.

When cleaning up warnings, shrink the baseline in the same change so they
cannot return unnoticed. Generate to a separate file, then review the diff.

```sh
tools/warnings/run.sh --emit > warnings.new &&
    mv warnings.new tools/warnings/baseline.txt
git diff -- tools/warnings/baseline.txt
```

Expect only deletions for cleanup. Investigate additions before accepting
any baseline change, including after a toolchain upgrade.
