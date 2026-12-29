// The few things QuestNav's tag code takes from Unity and from generated code.
namespace QuestNav.Utils
{
    public static class QueuedLogger
    {
        public static bool Print;

        private static void Write(string s)
        {
            if (Print) System.Console.Error.WriteLine(s);
        }

        public static void Log(string s) => Write(s);
        public static void LogWarning(string s) => Write(s);
        public static void LogError(string s) => Write(s);
    }
}

namespace QuestNav.Protos.Generated
{
    public enum AlignmentState { Unaligned, PoseReset, TagAligned, Realigning }
}

namespace Wpi.Proto
{
    public class ProtobufTranslation3d { public double X { get; set; } public double Y { get; set; } public double Z { get; set; } }
    public class ProtobufQuaternion { public double W { get; set; } public double X { get; set; } public double Y { get; set; } public double Z { get; set; } }
    public class ProtobufRotation3d { public ProtobufQuaternion Q { get; set; } }
    public class ProtobufPose3d { public ProtobufTranslation3d Translation { get; set; } public ProtobufRotation3d Rotation { get; set; } }
    public class ProtobufTransform3d { public ProtobufTranslation3d Translation { get; set; } public ProtobufRotation3d Rotation { get; set; } }
}
