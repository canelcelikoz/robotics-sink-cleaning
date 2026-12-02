package exercises;

import com.kuka.roboticsAPI.RoboticsAPIContext;
import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;
import com.kuka.roboticsAPI.controllerModel.sunrise.*;
import com.kuka.roboticsAPI.deviceModel.*;
import com.kuka.roboticsAPI.geometricModel.*;
import com.kuka.roboticsAPI.motionModel.*;
import com.kuka.roboticsAPI.motionModel.controlModeModel.JointImpedanceControlMode;
import java.util.*;
import java.util.concurrent.*;
import java.util.concurrent.atomic.AtomicBoolean;
import sinkcleaning.survey.*;
import static com.kuka.roboticsAPI.motionModel.BasicMotions.ptp;

/** Task 15: capture points and compare the real sink with the bundled bowl mesh. */
public final class Task_15_CheckSinkMesh {
    private Task_15_CheckSinkMesh() { }
    public static void main(String[] args) throws Exception {
        // Opening the interface/preview does not initialize Sunrise or contact the controller.
        SurveyWindow.launch(args,Hardware::connect);
    }
    private static final class Hardware extends RoboticsAPIApplication implements SurveyRobot {
        private final RoboticsAPIContext context;
        private final LBR robot;
        private final Tool tool;
        private final SunriseExecutionService execution;
        private final String details;
        private final List<IMotionContainer> owned=new CopyOnWriteArrayList<>();
        private final AtomicBoolean running=new AtomicBoolean(),stop=new AtomicBoolean(true),cancelling=new AtomicBoolean();
        private volatile boolean closed=false,failed=false;
        private volatile String guideState="Idle";

        static SurveyRobot connect(String toolName) {
            RoboticsAPIContext.useGracefulInitialization(true);
            RoboticsAPIContext context=RoboticsAPIContext.createFromResource(Task_15_CheckSinkMesh.class,"RoboticsAPI.config.xml");
            try{return new Hardware(context,toolName);}catch(RuntimeException e){context.dispose();throw e;}
        }
        private Hardware(RoboticsAPIContext context,String toolName) {
            super(context);this.context=context;
            SunriseController controller=(SunriseController)context.getDefaultController();
            execution=controller.getExecutionService();robot=context.getDeviceFromType(LBR.class);
            // Same SDK/template/TCP path as Tasks 10/11, without creating the legacy motion control GUI.
            if(execution.getActiveContainerCount()!=0)throw new IllegalStateException("Another motion is active; close the other robot application first");
            tool=getApplicationData().createFromTemplate(toolName);tool.attachTo(robot.getFlange());tool.setDefaultMotionFrame(tool.getFrame("/TCP"));
            com.kuka.roboticsAPI.geometricModel.math.Transformation tcp=tool.getDefaultMotionFrame().getTransformationFromParent();
            details="Robot="+robot.getName()+"; tool="+toolName+"/TCP; mass="+tool.getLoadData().getMass()+" kg; CoM="+tool.getLoadData().getCenterOfMass()
                    +"; TCP mm/rad="+Arrays.toString(new double[]{tcp.getX(),tcp.getY(),tcp.getZ(),tcp.getAlphaRad(),tcp.getBetaRad(),tcp.getGammaRad()})
                    +"; coordinates=robot root; sequential TCP/joint reads";
            System.out.println(details);
        }
        @Override public void run(){ }
        @Override public String description(){return details;}
        @Override public SurveySession.Point read(int reference,String label) {
            if(closed)throw new IllegalStateException("Connection closed");
            long start=System.nanoTime(),time=System.currentTimeMillis();
            Frame p=robot.getCurrentCartesianPosition(tool.getDefaultMotionFrame(),robot.getRootFrame());
            double[] q=robot.getCurrentJointPosition().get();
            return new SurveySession.Point(reference,label,time,(System.nanoTime()-start)/1e6,
                    new double[]{p.getX(),p.getY(),p.getZ(),p.getAlphaRad(),p.getBetaRad(),p.getGammaRad()},q);
        }
        private void ready() {
            if(closed||stop.get())throw new IllegalStateException("Guiding stop requested");
            if(robot.getOperationMode()!=OperationMode.T1 || !robot.isReadyToMove() || execution.isPaused())
                throw new IllegalStateException("Guiding requires T1, ready robot and unpaused execution; use the lab procedure");
        }
        private IMotionContainer submit(JointPosition target,JointImpedanceControlMode mode) {
            ready();guideState="Submitting course guiding motion";
            IMotionContainer m=robot.moveAsync(ptp(target).setMode(mode));owned.add(m);
            // A stop while moveAsync was pending must also cancel the newly returned handle.
            if(stop.get()){m.cancel();throw new IllegalStateException("Stopped during motion submission");}
            return m;
        }
        @Override public void prepareGuiding() {
            if(failed||closed||cancelling.get()||!owned.isEmpty())throw new IllegalStateException("Previous guiding state is unresolved; restart after lab recovery");
            if(!running.compareAndSet(false,true))throw new IllegalStateException("Guiding already outstanding");
            stop.set(false);
        }
        @Override public void guide() throws Exception {
            try {
                ready();if(execution.getActiveContainerCount()!=0)throw new IllegalStateException("Another motion is active");
                // Preserve the working course loop's stiffness/damping and maintenance timeout.
                ParameterConfiguration.Current.addParameter("JntStateSpaceCtrl@"+robot.getName(),"MAINTAINTIMEOUT",30.0);
                JointPosition target=robot.getCurrentJointPosition();
                JointImpedanceControlMode mode=new JointImpedanceControlMode(0,0,0,0,0,0,0);
                mode.setDamping(.7,.7,.7,.7,.7,.7,.7);
                IMotionContainer active=submit(target,mode);
                while(!stop.get()) {
                    IMotionContainer next=submit(target,mode);
                    guideState="Soft guiding requested - position tip manually";
                    while(!stop.get()) {
                        ready();
                        try{active.await(100,TimeUnit.MILLISECONDS);break;}catch(TimeoutException pending){ }
                    }
                    if(stop.get())break;
                    active.validate();if(active.hasError())throw new IllegalStateException("Guiding motion error");
                    owned.remove(active);active=next;
                }
            } catch(Exception e) {
                if(!stop.get()){failed=true;guideState="Guiding error: "+e.getMessage();throw e;}
            } finally {
                stop.set(true);
                try {
                    for(IMotionContainer m:owned) {
                        m.cancel();
                        // Await termination rather than treating a cancellation request as a stopped robot.
                        try{m.await(2,TimeUnit.SECONDS);}catch(RuntimeException cancelled){if(!m.isFinished())throw cancelled;}
                        if(!m.isFinished())throw new IllegalStateException("Motion termination not confirmed");
                        owned.remove(m);
                    }
                    if(!failed)guideState="Guiding finished";
                } catch(Exception e){failed=true;guideState="STOP UNCONFIRMED - use lab stop: "+e.getMessage();throw e;}
                finally{running.set(false);}
            }
        }
        @Override public void stopGuiding() {
            stop.set(true);
            if(running.get())guideState="Stop requested; waiting for motion termination";
            if(!owned.isEmpty()&&cancelling.compareAndSet(false,true)) {
                Thread t=new Thread(()->{
                    try{for(IMotionContainer m:owned)m.cancel();}
                    catch(RuntimeException e){failed=true;guideState="Cancel failed - use lab stop: "+e.getMessage();}
                    finally{cancelling.set(false);}
                },"survey-cancel");t.setDaemon(true);t.start();
            }
        }
        @Override public boolean guiding(){return running.get()||cancelling.get()||!owned.isEmpty();}
        @Override public String guidingStatus(){return guideState;}
        @Override public void close() {
            stop.set(true);if(guiding())throw new IllegalStateException("Guiding/cancellation still outstanding; use lab stop and wait before closing");
            closed=true;context.dispose();
        }
    }
}
