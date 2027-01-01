# That OTTER Nav's website

The landing page, made with Vue.

```bash
pnpm install
pnpm run dev            # a local copy that follows your edits
pnpm run build          # the finished page, in dist/
pnpm prettier --write . # formatting, checked in CI
```

It is not published yet. [Publishing and Releasing](../docs/source/docs/contributing/developer-docs/releasing.md#website) says how to put it on GitHub Pages.

- **Name:** always use `Wordmark.vue`, which draws "That OTTER Nav" with the logo's own lettering (Pirulen and Squarefont). The page loads neither font.
- **Colors:** only the team's blue, gray, white and black, defined at the top of `src/css/main.css`. The logo's yellow is for small marks, never for text.
- **Chart:** its data, `src/data/matches.json`, comes from the benchmark results. After they change, run `python website/scripts/match_errors.py` from the repository's root, and update the figures in `App.vue`.
