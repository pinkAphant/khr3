# Releasing KHR3

KHR3 publishes all seven packages from `.github/workflows/publish.yml` on Node 24 and 26. The workflow builds workspace declarations before typechecking, runs the complete test suite, packs every workspace, publishes with GitHub OIDC provenance, waits for registry availability, and creates the GitHub release.

## Normal release

1. Keep every workspace and the root package on the same version.
2. Update internal `@khr3/*` dependency versions and `package-lock.json` together.
3. Run `npm ci`, then `npm run build && npm run typecheck && npm test` from a checkout without generated `dist` folders.
4. Push the version change to `main`. Do not create the tag manually; the verified workflow creates it.

## Bootstrap a new package

npm requires a package to exist before a trusted publisher can be attached. For each new public package, first publish the verified tarball with an interactive maintainer login and one-time password:

```sh
npm publish path/to/package.tgz --access public --ignore-scripts
```

Then use npm 11.21.3 or newer to authorize this repository's exact workflow for direct publishing:

```sh
npx npm@11.21.3 trust github @khr3/PACKAGE \
  --repo pinkAphant/khr3 --file publish.yml --allow-publish --yes
```

Complete npm's interactive 2FA request. Confirm with `npx npm@11.21.3 trust list @khr3/PACKAGE`, then rerun the failed GitHub release jobs. Existing versions are skipped, and the release job waits until npm serves every version.

Keep GitHub-hosted runners, `id-token: write`, the repository URL, and `publish.yml` unchanged unless the npm trusted-publisher configuration is updated to match. Never replace OIDC with a long-lived publish token in the workflow.
