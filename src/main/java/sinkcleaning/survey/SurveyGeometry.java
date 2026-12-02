package sinkcleaning.survey;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.util.*;

/** Millimetre geometry, rigid point registration, and distance to triangle interiors/edges. */
public final class SurveyGeometry {
    private SurveyGeometry() { }
    public static final String[] LANDMARK_NAMES = {"A - faucet-side rim (+X)", "B - +Y rim", "C - opposite rim (-X)", "D - -Y rim"};
    public static final double[][] LANDMARKS = {{230,0,0},{0,300,0},{-230,0,0},{0,-300,0}};
    public static double[] add(double[] a, double[] b) { return new double[]{a[0]+b[0],a[1]+b[1],a[2]+b[2]}; }
    public static double[] sub(double[] a, double[] b) { return new double[]{a[0]-b[0],a[1]-b[1],a[2]-b[2]}; }
    public static double[] scale(double[] a, double s) { return new double[]{a[0]*s,a[1]*s,a[2]*s}; }
    public static double dot(double[] a, double[] b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }
    public static double norm(double[] a) { return Math.sqrt(dot(a,a)); }
    public static double[] cross(double[] a, double[] b) { return new double[]{a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]}; }
    public static void finite(double[] a) { for(double v:a) if(!Double.isFinite(v)) throw new IllegalArgumentException("Non-finite coordinate"); }

    public static final class Transform {
        public final double[][] rotation;
        public final double[] translation;
        public final double rms;
        Transform(double[][] r, double[] t, double rms) { rotation=r; translation=t; this.rms=rms; }
        public double[] apply(double[] p) {
            double[] v=translation.clone();
            for(int i=0;i<3;i++) for(int j=0;j<3;j++) v[i]+=rotation[i][j]*p[j];
            return v;
        }
        public double[] inverse(double[] p) {
            double[] v=new double[3], d=sub(p,translation);
            for(int i=0;i<3;i++) for(int j=0;j<3;j++) v[i]+=rotation[j][i]*d[j];
            return v;
        }
    }

    /** Least-squares rigid transform from model coordinates to measured robot-root coordinates. No scale fit. */
    public static Transform fit(List<double[]> model, List<double[]> measured) {
        if(model.size()!=measured.size() || model.size()<3) throw new IllegalArgumentException("Capture at least three different rim references");
        checkSpread(model); checkSpread(measured);
        double[] a=mean(model), b=mean(measured);
        double[][] s=new double[3][3];
        for(int k=0;k<model.size();k++) {
            double[] x=sub(model.get(k),a), y=sub(measured.get(k),b);
            for(int i=0;i<3;i++) for(int j=0;j<3;j++) s[i][j]+=x[i]*y[j];
        }
        double xx=s[0][0],xy=s[0][1],xz=s[0][2],yx=s[1][0],yy=s[1][1],yz=s[1][2],zx=s[2][0],zy=s[2][1],zz=s[2][2];
        double[][] n={{xx+yy+zz,yz-zy,zx-xz,xy-yx},{yz-zy,xx-yy-zz,xy+yx,zx+xz},{zx-xz,xy+yx,-xx+yy-zz,yz+zy},{xy-yx,zx+xz,yz+zy,-xx-yy+zz}};
        double[][] eigen={{1,0,0,0},{0,1,0,0},{0,0,1,0},{0,0,0,1}};
        for(int iter=0;iter<100;iter++) {
            int p=0,q=1;
            for(int i=0;i<4;i++) for(int j=i+1;j<4;j++) if(Math.abs(n[i][j])>Math.abs(n[p][q])) {p=i;q=j;}
            if(Math.abs(n[p][q])<1e-10) break;
            double theta=.5*Math.atan2(2*n[p][q],n[q][q]-n[p][p]), c=Math.cos(theta), sn=Math.sin(theta);
            double pp=n[p][p],qq=n[q][q],pq=n[p][q];
            for(int k=0;k<4;k++) if(k!=p && k!=q) {
                double kp=n[k][p],kq=n[k][q];
                n[k][p]=n[p][k]=c*kp-sn*kq; n[k][q]=n[q][k]=sn*kp+c*kq;
            }
            n[p][p]=c*c*pp-2*c*sn*pq+sn*sn*qq; n[q][q]=sn*sn*pp+2*c*sn*pq+c*c*qq;
            n[p][q]=n[q][p]=0;
            for(int k=0;k<4;k++) { double kp=eigen[k][p],kq=eigen[k][q]; eigen[k][p]=c*kp-sn*kq; eigen[k][q]=sn*kp+c*kq; }
        }
        int best=0; for(int i=1;i<4;i++) if(n[i][i]>n[best][best]) best=i;
        double w=eigen[0][best],x=eigen[1][best],y=eigen[2][best],z=eigen[3][best];
        double[][] r={{1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)},{2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)},{2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)}};
        Transform zero=new Transform(r,new double[3],0);
        double[] t=sub(b,zero.apply(a));
        Transform result=new Transform(r,t,0); double sum=0;
        for(int i=0;i<model.size();i++) { double d=norm(sub(result.apply(model.get(i)),measured.get(i))); sum+=d*d; }
        return new Transform(r,t,Math.sqrt(sum/model.size()));
    }
    private static double[] mean(List<double[]> points) {
        double[] sum=new double[3]; for(double[] p:points) sum=add(sum,p); return scale(sum,1.0/points.size());
    }
    private static void checkSpread(List<double[]> points) {
        for(double[] p:points) {if(p.length!=3) throw new IllegalArgumentException("Expected XYZ"); finite(p);}
        double span=0, area=0;
        for(int i=1;i<points.size();i++) {
            double[] a=sub(points.get(i),points.get(0)); span=Math.max(span,norm(a));
            for(int j=i+1;j<points.size();j++) area=Math.max(area,norm(cross(a,sub(points.get(j),points.get(0)))));
        }
        if(span<1 || area/(span*span)<.01) throw new IllegalArgumentException("References are coincident or almost collinear; use spread-out rim locations");
    }
    public static final class Nearest {
        public final double[] point;
        public final double distance;
        Nearest(double[] p,double d) {point=p;distance=d;}
    }
    public static final class Mesh {
        public final List<double[][]> triangles=new ArrayList<>();
        public final byte[] bytes;
        public final String sha256;
        public Mesh(InputStream input) throws Exception {
            if(input==null) throw new IOException("Missing bundled bowl.obj");
            ByteArrayOutputStream out=new ByteArrayOutputStream();
            try(InputStream in=input) {byte[] buffer=new byte[4096];int n;while((n=in.read(buffer))!=-1) out.write(buffer,0,n);}
            bytes=out.toByteArray();
            StringBuilder hash=new StringBuilder();for(byte b:MessageDigest.getInstance("SHA-256").digest(bytes)) hash.append(String.format(Locale.ROOT,"%02x",b&255));
            sha256=hash.toString();
            List<double[]> vertices=new ArrayList<>();
            for(String line:new String(bytes,StandardCharsets.UTF_8).split("\\R")) {
                String[] p=line.trim().split("\\s+");
                if(p[0].equals("v")) {double[] v={Double.parseDouble(p[1]),Double.parseDouble(p[2]),Double.parseDouble(p[3])};finite(v);vertices.add(v);}
                if(p[0].equals("f")) {
                    if(p.length!=4) throw new IOException("Only triangle OBJ faces supported");
                    double[][] tri={vertices.get(Integer.parseInt(p[1])-1),vertices.get(Integer.parseInt(p[2])-1),vertices.get(Integer.parseInt(p[3])-1)};
                    if(norm(cross(sub(tri[1],tri[0]),sub(tri[2],tri[0])))<1e-9) throw new IOException("Degenerate mesh triangle");
                    triangles.add(tri);
                }
            }
            if(triangles.isEmpty()) throw new IOException("Empty mesh");
        }
        public Nearest nearest(double[] p) {
            finite(p);double best=Double.POSITIVE_INFINITY;double[] near=null;
            for(double[][] t:triangles) {double[] q=closest(p,t[0],t[1],t[2]);double d=norm(sub(q,p));if(d<best){best=d;near=q;}}
            return new Nearest(near,best);
        }
    }
    /** Closest point on a closed triangle (including its edges). */
    public static double[] closest(double[] p,double[] a,double[] b,double[] c) {
        double[] ab=sub(b,a),ac=sub(c,a),ap=sub(p,a);double d1=dot(ab,ap),d2=dot(ac,ap);
        if(d1<=0&&d2<=0)return a.clone();
        double[] bp=sub(p,b);double d3=dot(ab,bp),d4=dot(ac,bp);if(d3>=0&&d4<=d3)return b.clone();
        double vc=d1*d4-d3*d2;if(vc<=0&&d1>=0&&d3<=0)return add(a,scale(ab,d1/(d1-d3)));
        double[] cp=sub(p,c);double d5=dot(ab,cp),d6=dot(ac,cp);if(d6>=0&&d5<=d6)return c.clone();
        double vb=d5*d2-d1*d6;if(vb<=0&&d2>=0&&d6<=0)return add(a,scale(ac,d2/(d2-d6)));
        double va=d3*d6-d5*d4;if(va<=0&&(d4-d3)>=0&&(d5-d6)>=0)return add(b,scale(sub(c,b),(d4-d3)/((d4-d3)+(d5-d6))));
        double denom=1/(va+vb+vc);return add(a,add(scale(ab,vb*denom),scale(ac,vc*denom)));
    }
}
