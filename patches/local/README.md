# Local patches

`main` mirrors upstream `DByte308/p3cExtended`; it carries no local changes so it
can fast-forward on every sync. Downstream fixes live on `local/*` branches and
in this directory, applied by the packaging PKGBUILD on top of the pinned fork
checkouts:

- `patches/local/monado/*.patch` applies to the Monado fork checkout.
- `patches/local/envision/*.patch` would apply to the Envision fork checkout in
  the same way.

Sync procedure: merge `main` into the `local/*` branch (keep this directory),
re-apply or rebase the patches, then bump the packaging pin to the branch commit.
A patch that upstream accepts is deleted from here on the next sync.
