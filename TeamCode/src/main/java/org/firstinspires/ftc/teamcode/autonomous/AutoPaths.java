package org.firstinspires.ftc.teamcode.autonomous;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
public class AutoPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(8.6368, 132.7951, 0);
    public final Pose end = poseFactory.of(8.6368, 113.0389, 0);
    public final Pose start2 = poseFactory.of(8.0472, 80.5187, 0);
    public final Pose end2 = poseFactory.of(8.2438, 99.675, 0);

    public Path startToEnd() {
        return line(start, end).constant(end);
    }
    public Path startToEnd2() {
        return line(start2, end2).constant(end2);
    }
}
