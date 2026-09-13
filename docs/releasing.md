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
3. Push the release commit on a reviewable branch, then push its annotated beta
   tag to `affinelab`. This publishes externally; pushing the tag is the release
   trigger. A manual Release creation is not required before the workflow runs.
4. Wait for all workflow steps, including CDN and Hub catalog publication. The
   GitHub Release is created before those steps, so its existence alone is not
   proof that publication finished.
5. Confirm the Release is a prerelease, download the generated binary and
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
