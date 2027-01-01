# Welcome!

First and foremost, welcome to That OTTER Nav development! We're pumped that you're interested to jump in, and help out!

Like most things in FIRST, That OTTER Nav is reliant on volunteers. It is built on PhotonVision, and these guidelines started as PhotonVision's.

## Getting Started

The very first thing we'd recommend - get your computer set up to be able to build and run That OTTER Nav. [Docs for that are here](building-photon.md).

To find something to do, look at [our issues](https://github.com/That-OTTER-Nav/That-OTTER-Nav/issues), or open one to talk about an idea.

From there - assign yourself to an issue if you intend to work it. Create a Fork in github, and make and test your changes. Once passing builds, meeting your expectations, and passing CI, open a pull request back to the main repo.

## Submitting A PR

Pull Requests are the mechanism used to ensure we only merge high-quality, reviewed, concrete, and organized changes to the codebase.

Things that peer reviewers will look for include:

* All CI checks are passing on the server.
* Documentation - does the PR match the issue? Is the description detailed?
* Cohesiveness - does the PR express a singular, related set of changes?
* Architecture - is the code consistent with other code around it? Is it maintainable for the long term?
* Testing - have unit tests been added as appropriate? Has the change been tested on real hardware?

Work as you can to clean up any changes requested. Once all changes are addressed, the contain should get merged, and included in the next release! Horary!

## Adding Your Team's Logo

If your team has contributed, add its logo to the README's [Contributors](https://github.com/That-OTTER-Nav/That-OTTER-Nav#contributors) section:

1. Put the image in the `team-logos` folder, named `frc_<team number>.<file type>`, for example `frc_4967.png`. PNG, JPG, GIF, SVG and WebP work.
2. In `README.md`, find **Teams** under **Contributors**. Copy the line of another team, and change the file name and the team number in all three places. Keep the list in order of team number, and leave the height at 100:

   ```html
   <img src="team-logos/frc_4967.png" alt="FRC Team 4967" title="FRC Team 4967" height="100" />
   ```

   `title` is the text that appears when someone hovers over the logo.
3. Open a pull request with both changes. You can also include them in the pull request with your contribution.

## General Developer Interaction

The main guiding principle: remember that we're all volunteers. While promptness is always appreciated (and occasionally required as release deadlines approach), it's important to remember each individual is only contributing when their personal schedule allows. Expect delays, prefer asynchronous communication, and be polite with reminders.

While most of the community members are either FIRST robotics mentors or students, our team is primarily focused on delivering high quality software. Mentorship can and does occur, but is not the primary goal. Members are expected to do their learning fairly independently.

Seek to build trust in the quality of your work. Think carefully on your opinions before asking others to think about them too.

Bias toward action, and productionizable code. Limit the number of active PR's to help keep focus.

Finally, be sure to embody the ethos of Gracious Professionalism in all your actions, on all platforms in the project. See more in our [code of conduct](https://github.com/PhotonVision/.github/blob/738dfcb792fdbfc2e8408c0135e389179fc483c0/codeofcoduct.md)

### AI-Generated Code

You don't need to tell us whether you used AI, or which one. We want code that works:

* It does what you say it does, and you have tested that.
* It doesn't break anything that worked before.

Show the evidence in the pull request, with a test against a benchmark. Run the same test on `main` and on your change, and give both results and the commands you used. For the odometry and AprilTag detection, [devTools/bench](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/README.md) has recordings and earlier results to compare with. Run the existing tests too, and say if there is something you could not test.

## Yearly Development Cycle

We are always looking to innovate and move forward, in the season as much as in the summer. You don't have to wait for the off-season to try something new.

During the season, teams have to be able to rely on every release:

* **Robot code that worked before keeps working.** An update must not force a team to change its code or its settings.
* **Every pull request performs as well as before, or better.** Show it with the same benchmark on `main` and on your change, as described above.

If a new idea can't promise that yet, add it as an option that is off by default. Teams can then try it when it suits them, and it can become the default once the results are in.

Pull requests are always welcome. Depending on their size, and on how much time people have, they may not be reviewed or merged immediately.

## Project Governance

The owner of the [repository](https://github.com/That-OTTER-Nav/That-OTTER-Nav) decides what gets merged. Ask questions in an issue there, not in PhotonVision's channels: their team doesn't work on this project.
