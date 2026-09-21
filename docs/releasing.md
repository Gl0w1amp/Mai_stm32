# Publishing test firmware

The release repository is `AffineLab/Mai_stm32` (local remote `affinelab`), with
default branch `G431`. Pushing a version tag invokes `build-stm32.yml`; do not
upload a locally CRC-patched binary as a signed release artifact.

| Tag suffix | Catalog channel | Signing key | GitHub prerelease | Stable latest.json |
|---|---|---|---|---|
| None, e.g. `v1.6.2` | stable | Release, key ID 1 | No | Updated |
| `-beta.N` or `-rc.N` | beta | Development, key ID 2 | Yes | Unchanged |
| `-dev.N` or `-alpha.N` | dev | Development, key ID 2 | Yes | Unchanged |

1. Check remote tags and releases; choose an unused version tag. Commit only the
   intended source, tests, documentation, and workflow changes.
2. Run the host tests and an ARM build. For beta releases, list remaining hardware
   validation and known limitations in the release notes.
3. Push the release commit on a reviewable branch and pass the pre-tag gate below.
4. Push its annotated tag to `affinelab`, and only that tag:
   `git push affinelab <tag>`. This publishes externally; pushing the tag is the
   release trigger. A manual Release creation is not required before the workflow
   runs, and must not be done (see [Do not](#do-not)).
5. Wait for all workflow steps, including CDN and Hub catalog publication. The
   GitHub Release is created before those steps, so its existence alone is not
   proof that publication finished.
6. Confirm the Release is a prerelease, download the generated binary and
   `.dev.sig`, and run `scripts/verify_firmware.py` with the explicit signature
   and `keys/dev_fw_pub.pem`. Verify CDN SHA-256/size and the Hub beta catalog
   record agree with the artifact. Confirm the stable latest entry is unchanged.

CI needs `DEV_FW_SIGNING_PRIV_PEM_B64`, the configured R2 credentials and endpoint,
and `HUB_FIRMWARE_PUBLISH_TOKEN`. Secret-name availability can be inspected without
reading values; successful use is established by the workflow run.

The Hub's numeric version is `major*65536 + minor*256 + patch`. Prerelease suffixes
do not participate in that number: beta.1 and beta.2 of the same core version
replace the same beta catalog record, while retaining separate GitHub tags and
CDN paths. Never reuse or move a published tag.

## Pre-tag gate

A tag build is the first time the CI toolchain, the CI source list and the Linux
host tests see the commit, and by then it is already publishing. Run the same
workflow without publishing first:

```
gh workflow run build-stm32.yml --repo AffineLab/Mai_stm32 --ref <branch>
gh run list --repo AffineLab/Mai_stm32 --workflow build-stm32.yml --branch <branch> --limit 1
gh run watch --repo AffineLab/Mai_stm32 <run id>
```

Wait for green before tagging. A branch push alone triggers nothing, and PR CI
only fires when the PR base is `G431`. The dispatched run executes the host
tests, builds, signs with the development key and uploads a workflow artifact;
the Release, CDN and Hub steps are skipped because the ref is not a tag.

Check in that run:

- A new `Core/Src/*.c` file must be listed by hand in `CSRCS` in
  `.github/workflows/build-stm32.yml`. The CI makefile is generated inline and
  does not glob `Core/Src`; a missing entry is a link error in CI only. The local
  `Release/` makefiles are gitignored: for a plain `make` the file must also be in
  `Release/Core/Src/subdir.mk` and `Release/objects.list`.
- Read the shipped size from the `arm-none-eabi-size` line of the "Build firmware"
  step, not from the local build: the CI toolchain (Ubuntu gcc and newlib) and
  the local ST toolchain produce different sizes. The application flash region
  is 94208 B (`text + data` must fit); RAM is 32512 B (`data + bss`).
  Reference, after the reset-guard round (run 35562641892, 2026-09-21): CI
  text 65536 + data 1532 = 67068 B, 27140 B free; the same commit built locally
  is 65428 B. v1.6.2-beta.1 shipped at 82832 B with 11376 B free. The image is
  linked without `-u _printf_float`: that option alone cost about 12.7 KB
  because it also pulls in dtoa, assert, fiprintf and abort, and nothing in the
  image formats a float. `tests/test_build_config.py` keeps the CI Makefile and
  `.cproject` in agreement on it and fails if a float conversion is ever
  printed without it (newlib-nano would silently print nothing).

## Do not

- **Do not create the GitHub Release by hand.** The workflow creates it with
  `gh release create`, which fails if a Release for the tag already exists, and
  the CDN and Hub steps after it never run. A hand-published Release also fires
  the workflow's `release` trigger and starts a second run.
- **Do not `git push --tags`.** Every pushed tag starts a publishing run. A clone
  can hold local-only legacy tags (the maintainer clone has `v0.1.2` and
  `v0.1.3`, which are not on `affinelab`); they parse as stable tags, so they
  would be signed with the release key and overwrite the stable `latest.json`.
  Push one tag by name.
- **Do not simply re-run a tag run that failed at or after "Create release on
  tag".** That step is not idempotent: once the Release exists, every re-run
  stops there, before CDN and Hub publication. A re-run is also a new build with
  a new timestamped file name, build time and hash, so it would not match the
  binary already attached to the Release. Fix forward with the next prerelease
  number (`-beta.N+1`); never move or reuse the tag. A run that failed before
  that step published nothing and can be re-run.

## Stable release

1. Put the stable tag on the same lineage as the prereleases that were validated:
   the validated commit itself, or a descendant of it. Do not rebuild the change
   on another branch and tag that.
2. A tag without a suffix is signed with the release key (key ID 1,
   `REL_FW_SIGNING_PRIV_PEM_B64`; the run fails without it), is published as a
   normal GitHub Release, and overwrites the stable `latest.json` that the
   updater offers to every user. Run the pre-tag gate on exactly that commit.
3. After the run is green, verify the binary with its `.sig` and
   `keys/rel_fw_pub.pem`, and check the CDN `latest.json` and the Hub stable
   record.
4. Then fast-forward `G431` to the tagged commit:
   `git push affinelab <tag>^{commit}:refs/heads/G431` (rejected unless it is a
   fast-forward; never force it). Do not squash-merge or rebase-merge a branch
   that carries published tags: both create new commits, the tags stay on commits
   outside `G431`, and `git describe --tags`, which generates the version header,
   no longer finds them from `G431`.
