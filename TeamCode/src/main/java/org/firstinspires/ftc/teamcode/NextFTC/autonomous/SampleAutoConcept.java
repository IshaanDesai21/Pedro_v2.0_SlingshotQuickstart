package org.firstinspires.ftc.teamcode.NextFTC.autonomous;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;

import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.pedropathing.geometry.BezierCurve;


import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rowanmcalpin.nextftc.core.command.Command;
import com.rowanmcalpin.nextftc.core.command.groups.ParallelGroup;
import com.rowanmcalpin.nextftc.core.command.groups.SequentialGroup;
import com.rowanmcalpin.nextftc.pedro.PedroOpMode;

import org.firstinspires.ftc.teamcode.NextFTC.subsystems.*;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.NextFTC.FollowPath;


@Autonomous(name = "NextFTC Autonomous ITD Concept")
public class SampleAutoConcept extends PedroOpMode {
    public SampleAutoConcept() {
        super(Extendo.INSTANCE, Lift.INSTANCE, IntakePivot.INSTANCE, ActiveIntake.INSTANCE,
                Arm.INSTANCE, ArmClaw.INSTANCE, ClawPivot.INSTANCE);
    }

    //Make Poses
    private final Pose startPose = new Pose(9, 111, Math.toRadians(270));
    private final Pose scorePose = new Pose(14, 129, Math.toRadians(315));
    private final Pose pickup1Pose = new Pose(37, 121, Math.toRadians(0));
    private final Pose pickup2Pose = new Pose(43, 130, Math.toRadians(0));
    private final Pose pickup3Pose = new Pose(49, 135, Math.toRadians(0));
    private final Pose parkPose = new Pose(60, 98, Math.toRadians(90));
    private final Pose parkControlPose = new Pose(60, 98, Math.toRadians(90));
    private Path scorePreload, park;
    private PathChain grabPickup1, grabPickup2, grabPickup3, scorePickup1, scorePickup2, scorePickup3;

    public void buildPaths() {
        scorePreload = new Path(new BezierLine(startPose, scorePose));
        scorePreload.setLinearHeadingInterpolation(startPose.getHeading(), scorePose.getHeading());

        grabPickup1 = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, pickup1Pose))
                .setLinearHeadingInterpolation(scorePose.getHeading(), pickup1Pose.getHeading())
                .build();

        scorePickup1 = follower.pathBuilder()
                .addPath(new BezierLine(pickup1Pose, scorePose))
                .setLinearHeadingInterpolation(pickup1Pose.getHeading(), scorePose.getHeading())
                .build();

        grabPickup2 = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, pickup2Pose))
                .setLinearHeadingInterpolation(scorePose.getHeading(), pickup2Pose.getHeading())
                .build();

        scorePickup2 = follower.pathBuilder()
                .addPath(new BezierLine(pickup2Pose, scorePose))
                .setLinearHeadingInterpolation(pickup2Pose.getHeading(), scorePose.getHeading())
                .build();

        grabPickup3 = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, pickup3Pose))
                .setLinearHeadingInterpolation(scorePose.getHeading(), pickup3Pose.getHeading())
                .build();

        scorePickup3 = follower.pathBuilder()
                .addPath(new BezierLine(pickup3Pose, scorePose))
                .setLinearHeadingInterpolation(pickup3Pose.getHeading(), scorePose.getHeading())
                .build();

        park = new Path(new BezierCurve(scorePose, /* Control Point */ parkControlPose, parkPose));
        park.setLinearHeadingInterpolation(scorePose.getHeading(), parkPose.getHeading());
    }

    public Command scorePreload() {
        return new SequentialGroup(
                new ParallelGroup(
                        new FollowPath(scorePreload),
                        AutonSequences.scoreHigh(follower)
                ),
                //Start active intake
                ActiveIntake.INSTANCE.in()
        );
    }

    public Command block1Cycle() {
        return new SequentialGroup(
                //Grab Block 1
                new ParallelGroup(
                        new FollowPath(grabPickup1),
                        AutonSequences.readyForPickup()
                ),
                AutonSequences.pickUp(3),
                AutonSequences.transferBlock(),

                //Score Pickup 1
                new ParallelGroup(
                        new FollowPath(scorePickup1),
                        AutonSequences.scoreHigh(follower)
                )
        );
    }

    public Command block2Cycle() {
        return new SequentialGroup(
                //Grab Block 2
                new ParallelGroup(
                        new FollowPath(grabPickup2),
                        AutonSequences.readyForPickup()
                ),
                AutonSequences.pickUp(3),
                AutonSequences.transferBlock(),

                //Score Pickup 2
                new ParallelGroup(
                        new FollowPath(scorePickup2),
                        AutonSequences.scoreHigh(follower)
                )
        );
    }

    public Command block3Cycle() {
        return new SequentialGroup(
                //Grab Block 3
                new ParallelGroup(
                        new FollowPath(grabPickup3),
                        AutonSequences.readyForPickup()
                ),
                AutonSequences.pickUp(3),
                AutonSequences.transferBlock(),

                //Score Pickup 1
                new ParallelGroup(
                        new FollowPath(scorePickup3),
                        AutonSequences.scorePickup3(follower)
                ),
                Extendo.INSTANCE.mini_out()
        );
    }

    public Command park() {
            return new ParallelGroup(
                    new FollowPath(park),
                    //reset all subsystems
                    Lift.INSTANCE.toDown(),
                    Extendo.INSTANCE.in(),
                    ActiveIntake.INSTANCE.idle()

            );
    }

    @Override
    public void onInit() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);
        buildPaths();
        ArmClaw.INSTANCE.close();
    }

    @Override
    public void onStartButtonPressed() {

        //Invoke scorePreload
        scorePreload().invoke();

        //Invoke Cycles
        block1Cycle().invoke();
        block2Cycle().invoke();
        block3Cycle().invoke();

        //Invoke Park
        park().invoke();
    }

}