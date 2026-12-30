# Contributing to `nimer-skp-codec`

Thank you for your interest in contributing to `nimer-skp-codec`.

## Developer Certificate of Origin (DCO 1.1)

Every commit submitted to this repository must certify the following statement
by adding a `Signed-off-by:` trailer (`git commit -s`):

```text
Developer Certificate of Origin
Version 1.1

Copyright (C) 2004, 2006 The Linux Foundation and its contributors.

Everyone is permitted to copy and distribute verbatim copies of this
license document, but changing it is not allowed.

Developer's Certificate of Origin 1.1

By making a contribution to this project, I certify that:

(a) The contribution was created in whole or in part by me and I
    have the right to submit it under the open source license
    indicated in the file; or

(b) The contribution is based upon previous work that, to the best
    of my knowledge, is covered under an appropriate open source
    license and I have the right under that license to submit that
    work with modifications, whether created in whole or in part
    by me; or

(c) The contribution was provided directly to me by some other
    person who certified (a), (b) or (c) and I have not modified
    it.

(d) I understand and agree that this project and the contribution
    are public and that a record of the contribution (including all
    patent licenses and disclaimers) is maintained indefinitely and
    may be redistributed consistent with this project and the open
    source license indicated in the file.
```

## Permissive Dependencies Only

All dependencies (including dev and build dependencies) must use permissive
licenses compatible with Apache-2.0 (such as `Apache-2.0`, `MIT`, `BSD-2-Clause`,
`BSD-3-Clause`, `ISC`, or `MPL-2.0`). Do not introduce copyleft dependencies or
code derived from copyleft projects.

## Synthetic Test Fixtures Only

Do not commit customer files, proprietary drawings, or third-party sample files.
All test inputs must be generated synthetically in code.

## Clean-Room & Pull Request Checklist

- Keep contributions factual and avoid third-party vendor or product marks.
- Run `cargo fmt --all -- --check`, `cargo clippy --all-targets -- -D warnings`,
  and `cargo test --all-targets` before opening a pull request.
- All accepted contributions are licensed under the Apache License, Version 2.0.
