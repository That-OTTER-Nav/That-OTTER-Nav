# Instructions for Coding Agents

The [contributing guidelines](docs/source/docs/contributing/guidelines.md) apply to every change. The [README](README.md#building) has the build commands.

## Show That It Works

- Test that the change does what you say it does.
- Check that it doesn't break existing functions: run `./gradlew test`, and `pnpm run test-unit` in `photon-client` if you changed the web interface.
- Compare against a benchmark: run the same test on `main` and on the change, and put both results and the commands in the pull request. [devTools/bench](devTools/bench/README.md) has the benchmarks for the odometry and AprilTag detection.
- Report only results you have measured. Say what failed and what you could not test.

## Commits and Pull Requests

- Describe the change and the evidence that it works, and nothing about the tool that wrote it.
- Don't add `Co-Authored-By` lines for AI tools, or lines such as "Generated with".
- Before a pull request, fix the formatting with `./gradlew spotlessApply`, and `pnpm run format` in `photon-client`.
