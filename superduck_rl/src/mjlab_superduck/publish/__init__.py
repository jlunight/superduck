"""Publish a policy to the Hugging Face Hub in the shape the superduck daemon loads.

`uv run publish` — see :mod:`mjlab_superduck.publish.cli`. The manifest contract is
`docs/policy-manifest.md` in the `pollen-robotics/microduck` repo (schema 2); the constants and
builder live in :mod:`mjlab_superduck.publish.manifest`.
"""
