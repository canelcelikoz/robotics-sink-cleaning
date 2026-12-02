package sinkcleaning.survey;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.util.*;
import static sinkcleaning.survey.SurveyGeometry.*;

/** Durable survey data; alignment references never contribute to surface error statistics. */
public final class SurveySession {
    public String hardware="", note="";
    public final List<Point> points=new ArrayList<>();
    public static final class Point {
        public final int reference; // -1 = independent surface check; 0..3 = named rim reference
        public final String name;
        public final long timeMillis;
        public final double readMillis;
        public final double[] pose, joints;
        public Point(int reference,String name,long time,double readMillis,double[] pose,double[] joints) {
            if(reference < -1 || reference > 3 || pose.length!=6 || joints.length!=7 || !Double.isFinite(readMillis) || readMillis<0)
                throw new IllegalArgumentException("Invalid survey point");
            finite(pose);finite(joints);
            this.reference=reference;this.name=name;timeMillis=time;this.readMillis=readMillis;this.pose=pose.clone();this.joints=joints.clone();
        }
        public double[] xyz(){return Arrays.copyOf(pose,3);}
    }
    public Transform alignment() {
        List<double[]> a=new ArrayList<>(),b=new ArrayList<>();Set<Integer> used=new HashSet<>();
        for(Point p:points) if(p.reference>=0) {
            if(!used.add(p.reference)) throw new IllegalArgumentException("Duplicate rim reference");
            a.add(LANDMARKS[p.reference]);b.add(p.xyz());
        }
        return fit(a,b);
    }
    public void add(Point point) {
        if(point.reference>=0) points.removeIf(p->p.reference==point.reference);
        points.add(point);
    }
    public void save(Path path,Mesh mesh) throws IOException {
        Properties data=new Properties();data.setProperty("schema","1");data.setProperty("mesh_sha256",mesh.sha256);
        data.setProperty("units","XYZ mm; ABC rad; joints rad; robot root frame");data.setProperty("hardware",hardware);data.setProperty("note",note);
        data.setProperty("count",Integer.toString(points.size()));
        for(int i=0;i<points.size();i++) {
            Point p=points.get(i);String k="point."+i+".";
            data.setProperty(k+"reference",Integer.toString(p.reference));data.setProperty(k+"name",p.name);
            data.setProperty(k+"time_ms",Long.toString(p.timeMillis));data.setProperty(k+"read_ms",Double.toString(p.readMillis));
            data.setProperty(k+"pose",numbers(p.pose));data.setProperty(k+"joints",numbers(p.joints));
        }
        atomicWrite(path,out->data.store(out,"Task 15 sink survey - raw measurements; model and root frames differ until aligned"));
    }
    public static SurveySession load(Path path,Mesh mesh) throws IOException {
        Properties data=new Properties();try(InputStream in=Files.newInputStream(path)){data.load(in);}
        if(!"1".equals(data.getProperty("schema")) || !mesh.sha256.equals(data.getProperty("mesh_sha256"))) throw new IOException("Unsupported survey or different bowl mesh");
        SurveySession s=new SurveySession();s.hardware=data.getProperty("hardware","");s.note=data.getProperty("note","");
        try {
            int count=Integer.parseInt(data.getProperty("count"));if(count<0||count>100000)throw new IllegalArgumentException("Invalid point count");
            Set<Integer> refs=new HashSet<>();
            for(int i=0;i<count;i++) {
                String k="point."+i+".";int ref=Integer.parseInt(data.getProperty(k+"reference"));
                if(ref>=0&&!refs.add(ref))throw new IllegalArgumentException("Duplicate reference");
                s.points.add(new Point(ref,Objects.requireNonNull(data.getProperty(k+"name")),Long.parseLong(data.getProperty(k+"time_ms")),Double.parseDouble(data.getProperty(k+"read_ms")),parse(data.getProperty(k+"pose")),parse(data.getProperty(k+"joints"))));
            }
        } catch(RuntimeException e){throw new IOException("Malformed survey: "+e.getMessage(),e);}
        return s;
    }
    public void exportCsv(Path file,Mesh mesh) throws IOException {
        Transform transform;
        try {transform=alignment();}catch(IllegalArgumentException notAligned){transform=null;}
        final Transform fit=transform;
        atomicWrite(file,out->{
            Writer w=new OutputStreamWriter(out,StandardCharsets.UTF_8);
            w.write("kind,label,time_ms,read_ms,root_x_mm,root_y_mm,root_z_mm,a_rad,b_rad,c_rad,model_x_mm,model_y_mm,model_z_mm,nearest_x_mm,nearest_y_mm,nearest_z_mm,gap_mm,reference_residual_mm,q1_rad,q2_rad,q3_rad,q4_rad,q5_rad,q6_rad,q7_rad\n");
            for(Point p:points) {
                w.write((p.reference<0?"surface":"reference")+",\""+p.name.replace("\"","\"\"")+"\","+p.timeMillis+","+p.readMillis+","+numbers(p.pose));
                if(fit==null) w.write(",,,,,,,,");
                else {
                    double[] local=fit.inverse(p.xyz());w.write(","+numbers(local));
                    if(p.reference<0) {Nearest n=mesh.nearest(local);w.write(","+numbers(n.point)+","+n.distance+",");}
                    else w.write(",,,,,"+norm(sub(local,LANDMARKS[p.reference])));
                }
                w.write(","+numbers(p.joints)+"\n");
            }
            w.flush();
        });
    }
    private interface Write {void accept(OutputStream out)throws IOException;}
    private static void atomicWrite(Path path,Write action)throws IOException {
        Path absolute=path.toAbsolutePath();Files.createDirectories(absolute.getParent());Path temp=Files.createTempFile(absolute.getParent(),".survey-",".tmp");
        try {
            try(OutputStream out=Files.newOutputStream(temp)){action.accept(out);}
            try{Files.move(temp,absolute,StandardCopyOption.ATOMIC_MOVE,StandardCopyOption.REPLACE_EXISTING);}
            catch(AtomicMoveNotSupportedException e){Files.move(temp,absolute,StandardCopyOption.REPLACE_EXISTING);}
        }finally{Files.deleteIfExists(temp);}
    }
    private static String numbers(double[] values){StringBuilder s=new StringBuilder();for(double v:values){if(s.length()>0)s.append(',');s.append(v);}return s.toString();}
    private static double[] parse(String text){String[] p=text.split(",");double[] a=new double[p.length];for(int i=0;i<p.length;i++)a[i]=Double.parseDouble(p[i]);return a;}
}
