// Runs QuestNav's own VioAprilTagPoseEstimator over recorded inputs.
//
//   fusion IN OUT [IN OUT ...]
//
// Lines of IN, in the order the headset would see them (poses are x y z qw qx qy qz):
//   C preset minTags                 confidence preset (0 permissive, 1 balanced, 2 strict)
//   R t pose                         robot code tells it where it is
//   V t pose                         the headset's tracking
//   T t pose stdXY stdZ tags ratio   one solved tag observation
//   O t                              write the pose
// OUT: t x y z qx qy qz qw state (0 unaligned, 1 told, 2 aligned on tags, 3 re-aligning)
using System;
using System.Globalization;
using System.IO;
using MathNet.Numerics.LinearAlgebra.Double;
using QuestNav.QuestNav.Estimation;
using QuestNav.QuestNav.Geometry;

for (int a = 0; a + 1 < args.Length; a += 2)
{
    var est = new VioAprilTagPoseEstimator();
    using var o = new StreamWriter(args[a + 1]);
    foreach (string line in File.ReadLines(args[a]))
    {
        string[] f = line.Split(' ');
        double N(int i) => double.Parse(f[i], CultureInfo.InvariantCulture);
        Pose3d P() => new Pose3d(new Translation3d(N(2), N(3), N(4)), new Rotation3d(new Quaternion(N(5), N(6), N(7), N(8))));
        switch (f[0])
        {
            case "C":
                est.SetConfidencePreset((ConfidencePreset)(int)N(1));
                est.SetMinimumTags((int)N(2));
                break;
            case "R":
                est.ResetPosition(P(), N(1));
                break;
            case "V":
                est.AddVioObservation(P(), N(1));
                break;
            case "T":
                var p = P();
                var sd = DenseMatrix.OfArray(new[,] { { N(9) }, { N(9) }, { N(10) } });
                est.AddAprilTagObservation(p.Translation, p.Rotation, N(1), sd, (int)N(11), N(12));
                break;
            case "O":
                var e = est.EstimatedPose;
                var q = e.Rotation.Quaternion;
                o.WriteLine(string.Join(" ", Array.ConvertAll(
                    new[] { N(1), e.X, e.Y, e.Z, q.X, q.Y, q.Z, q.W, (int)est.AlignmentState },
                    x => x.ToString("R", CultureInfo.InvariantCulture))));
                break;
        }
    }
}
