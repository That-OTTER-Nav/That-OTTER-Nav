# Publishing and Releasing

This page is for the owner of the repository. The first four sections are set up once. After that, a release is one pushed tag.

| What | Where | Published by |
|---|---|---|
| Documentation | [Read the Docs](https://about.readthedocs.com) | Read the Docs, on every push to `main` |
| PhotonLib, for robot projects | GitHub Pages of `That-OTTER-Nav/that-otter-nav-maven` | `build.yml`, on a version tag |
| PhotonLib, in WPILib's list | Pull request at `wpilibsuite/vendor-json-repo` | `vendor-json-pr.yml`, when a release is published (disabled for now) |
| Program and images | GitHub Releases of this repository | `build.yml` on a version tag, as a draft |
| Website | GitHub Pages of this repository | `website.yml`, by hand |

## Read the Docs

1. Sign up at [app.readthedocs.org](https://app.readthedocs.org/accounts/signup/) with **GitHub**, and give it access to the `That-OTTER-Nav` organization.
2. Choose **Add project**, search for `That-OTTER-Nav`, and select it.
3. Set the name to `that-otter-nav`. It becomes the address: `https://that-otter-nav.readthedocs.io`. Keep the default branch `main`, and finish. The settings for the build are already in `.readthedocs.yaml`.
4. The first build starts by itself and takes a few minutes. If it fails, open it to see the log. Warnings count as errors here.
5. In the project's **Settings**, turn on **Build pull requests for this project** to get a preview of every pull request.

`latest` always follows `main`. To keep a release's documentation online as well, open **Versions** after the release and activate its tag.

If the name is taken and you choose another, change the address in `README.md` and in `website/src/App.vue`.

## Maven Repository for PhotonLib

WPILib downloads a vendor library from a Maven repository, which is only a folder of files on a web server. Ours is a second GitHub repository, published with GitHub Pages. The address is already in `build.gradle` (`releaseMavenURL`).

1. **Create the repository.** On GitHub, create a new **public** repository `that-otter-nav-maven` under the `That-OTTER-Nav` organization, and check **Add a README file** so that it has a `main` branch.
2. **Turn on Pages.** In the new repository, go to **Settings > Pages**. Under **Source** choose **Deploy from a branch**, then `main` and `/ (root)`, and **Save**.
3. **Make a key** that lets our build push to it. In a terminal, with an empty passphrase:

   ```
   ssh-keygen -t ed25519 -f maven_deploy_key -C maven-deploy
   ```

4. **Add the public half to the new repository.** In `that-otter-nav-maven`, go to **Settings > Deploy keys > Add deploy key**. Paste the contents of `maven_deploy_key.pub`, check **Allow write access**, and save.
5. **Add the private half to this repository.** In `That-OTTER-Nav/That-OTTER-Nav`, go to **Settings > Secrets and variables > Actions > New repository secret**. Name it `MAVEN_DEPLOY_KEY`, and paste all of `maven_deploy_key`, including its first and last line.
6. **Delete both files** from your computer.

Teams then install PhotonLib with this address, as {ref}`Installing PhotonLib <docs/programming/photonlib/adding-vendordep:Installing PhotonLib>` describes:

```
https://that-otter-nav.github.io/that-otter-nav-maven/releases/photonlib.json
```

Betas get their own file, `photonlib-beta.json`, in the same folder.

:::{note}
One version is about 120 MB, and GitHub Pages allows 1 GB, so there is room for about eight. Delete the oldest versions' folders before that. Robot projects that still use a deleted version stop building on computers that have not downloaded it.
:::

## List of Vendor Dependencies

WPILib keeps its own list of vendor dependencies in [vendor-json-repo](https://github.com/wpilibsuite/vendor-json-repo). Our library has its own ID there, so it does not replace PhotonVision's. The workflow `vendor-json-pr.yml` can open the pull request for each release, but it is **disabled for now**. To enable it:

1. **Fork the repository.** Fork `wpilibsuite/vendor-json-repo` to the `That-OTTER-Nav` organization and keep its name.
2. **Open the first pull request by hand.** The workflow can only add versions of a library that the list already knows. Download `photonlib-VERSION.json` from our release, rename it to `that-otter-nav-photonlib-VERSION.json`, and put it in the folder of its `frcYear`. In the same pull request, add an entry to that year's `_metadata.json`:

   ```json
   {
     "uuid": "81d6826a-603b-479b-905f-f17eac30f178",
     "name": "PhotonLib (That OTTER Nav)",
     "description": "PhotonLib for That OTTER Nav, a fork of PhotonVision with visual-inertial odometry",
     "website": "https://that-otter-nav.readthedocs.io"
   }
   ```

   WPILib decides case by case which libraries it accepts. Every new year has its own metadata file, so check there that our entry is in it.
3. **Make a token.** On GitHub, go to **Settings > Developer settings > Personal access tokens > Tokens (classic)**, and create one with the scopes `public_repo` and `workflow`. Its owner needs write access to the fork, and the pull requests appear under that name.
4. **Add the token to this repository.** Go to **Settings > Secrets and variables > Actions > New repository secret**, and name it `PUBLISH_VENDOR_JSON_TOKEN`.
5. **Allow the action it uses.** WPILib's action uses another one to open the pull request. Go to **Settings > Actions > General**, and add `peter-evans/create-pull-request@*` to the list of allowed actions.
6. **Turn it on.** Go to **Settings > Secrets and variables > Actions > Variables**, and add the repository variable `VENDOR_JSON_PR_ENABLED` with the value `true`. Delete it to turn the workflow off again.

After that, publishing a release opens the pull request. Alphas, betas and release candidates are skipped. For a release that is already public, use **Actions > Vendor JSON PR > Run workflow** and enter its tag.

## Website

1. In this repository, go to **Settings > Pages** and set **Source** to **GitHub Actions**.
2. Go to **Actions > Website > Run workflow**, check **Publish**, and run it.

It appears at `https://that-otter-nav.github.io/That-OTTER-Nav/`.

## Making a Release

Tags start with the year, without a `v`: `2026-R303`, `2027.1.0`. A tag with `-alpha`, `-beta` or `-rc` in it, such as `2027.1.0-beta-1`, is a pre-release.

1. Check that `main` has everything, and that its last build passed (**Actions > Build**).
2. Tag it and push the tag:

   ```
   git tag -a 2026-R303 -m 2026-R303
   git push origin 2026-R303
   ```

3. The **Build** workflow builds everything, makes a **draft** release with the programs, images and PhotonLib, and publishes PhotonLib to the Maven repository.
4. Flash an image from the draft and try it on a real device.
5. On the **Releases** page, open the draft, edit the notes, and choose **Publish release**. Once it is enabled, this also opens the pull request for {ref}`WPILib's list <docs/contributing/developer-docs/releasing:List of Vendor Dependencies>`.

PhotonLib is public from step 3 on, so set up the Maven repository first. Never move a tag to another commit: computers keep the first copy of a version that they downloaded.

:::{note}
Rule [R303](https://frctools.com/2026/rule/R303) allows robot software written before Kickoff only if its source files are public before Kickoff. The source is public as soon as it is pushed to this repository. A draft release is not public until step 5.
:::

## Trying PhotonLib Without Publishing

`./gradlew publishToMavenLocal` puts it in this computer's own Maven repository. See {ref}`Using PhotonLib Builds <docs/contributing/building-photon:Using PhotonLib Builds>`.
