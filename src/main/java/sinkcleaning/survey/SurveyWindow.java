package sinkcleaning.survey;

import java.awt.*;
import java.awt.event.*;
import java.awt.image.BufferedImage;
import java.io.*;
import java.nio.file.*;
import java.util.*;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import javax.imageio.ImageIO;
import javax.swing.*;
import javax.swing.border.EmptyBorder;
import javax.swing.table.DefaultTableModel;
import javax.xml.parsers.DocumentBuilderFactory;
import org.w3c.dom.NodeList;
import static sinkcleaning.survey.SurveyGeometry.*;

/** Swing measurement interface. All controller calls run off the event dispatch thread. */
public final class SurveyWindow {
    private final SurveyRobot.Factory factory;
    private final Mesh mesh;
    private final boolean preview;
    private SurveySession session=new SurveySession();
    private Transform fit;
    private SurveyRobot robot;
    private Path sessionFile;
    private boolean inspecting=false,dirty=false,connecting=false,closing=false;
    private final AtomicBoolean reading=new AtomicBoolean();
    private final JLabel status=new JLabel("Open offline. Connect when ready to collect points."),live=new JLabel("TCP: not connected"),alignment=new JLabel(),metrics=new JLabel(),saved=new JLabel("Each capture is saved automatically."),guideStatus=new JLabel("Guiding: idle");
    private final JComboBox<String> tools=new JComboBox<>(),references=new JComboBox<>(LANDMARK_NAMES);
    private final JCheckBox calibrated=new JCheckBox("Physical contact tip matches the configured TCP");
    private final JTextField label=new JTextField("P1"),note=new JTextField();
    private final JButton connect=new JButton("Connect robot"),captureRef=new JButton("Capture selected reference"),capturePoint=new JButton("Capture surface point"),guide=new JButton("Start soft guiding"),stop=new JButton("STOP guiding");
    private final DefaultTableModel rows=new DefaultTableModel(new String[]{"Type","Label","Root X","Root Y","Root Z","Gap mm"},0){@Override public boolean isCellEditable(int r,int c){return false;}};
    private final JTable table=new JTable(rows);
    private final MeshCanvas canvas=new MeshCanvas();
    private JFrame window;
    private JPanel root;
    private javax.swing.Timer timer;
    private long lastReadNanos=0,readStartedNanos=0;
    private String liveText="TCP: not connected";

    public static void launch(String[] args,SurveyRobot.Factory factory) throws Exception {
        boolean preview=args.length>0&&args[0].equals("--preview");
        boolean render=args.length==2&&args[0].equals("--render-preview");
        if(args.length>0&&!preview&&!render)throw new IllegalArgumentException("Arguments: none, --preview, or --render-preview output.png");
        Mesh mesh=new Mesh(SurveyWindow.class.getResourceAsStream("/sink-survey/bowl.obj"));
        SwingUtilities.invokeAndWait(()->{
            for(Object key:Collections.list(UIManager.getDefaults().keys()))if(key.toString().endsWith(".font"))UIManager.put(key,new Font("Dialog",Font.PLAIN,13));
            SurveyWindow ui=new SurveyWindow(factory,mesh,preview||render);ui.build();
            if(render) {
                try {
                    ui.root.setSize(1380,920);layout(ui.root);
                    BufferedImage image=new BufferedImage(1380,920,BufferedImage.TYPE_INT_RGB);
                    Graphics2D g=image.createGraphics();ui.root.printAll(g);g.dispose();
                    Path path=Paths.get(args[1]).toAbsolutePath();Files.createDirectories(path.getParent());ImageIO.write(image,"png",path.toFile());
                }catch(IOException e){throw new UncheckedIOException(e);}
            }else ui.show();
        });
    }
    private static void layout(Container c){c.doLayout();for(Component x:c.getComponents())if(x instanceof Container)layout((Container)x);}
    private SurveyWindow(SurveyRobot.Factory factory,Mesh mesh,boolean preview){this.factory=factory;this.mesh=mesh;this.preview=preview;}
    private JPanel build() {
        root=new JPanel(new BorderLayout(16,12));root.setBorder(new EmptyBorder(18,18,14,18));root.setBackground(new Color(242,245,248));
        JPanel header=new JPanel(new GridLayout(0,1,0,4));header.setOpaque(false);
        JLabel title=new JLabel("Task 15  /  Compare the real sink with its mesh");title.setFont(new Font("Dialog",Font.BOLD,22));header.add(title);
        header.add(new JLabel(preview?"OFFLINE PREVIEW - synthetic points, no robot connection":"Capture rim references, then measure independent surface points. All distances are in millimetres."));
        root.add(header,BorderLayout.NORTH);
        JPanel side=new JPanel(){@Override public Dimension getPreferredSize(){return new Dimension(350,super.getPreferredSize().height);}};side.setLayout(new BoxLayout(side,BoxLayout.Y_AXIS));side.setOpaque(false);
        section(side,"1  Set up measurement");
        for(String name:toolNames())tools.addItem(name);
        if(hasTool("EXERCISE_TOO"))tools.setSelectedItem("EXERCISE_TOO");else tools.setSelectedItem("EXERCISE_TOOL");
        side.add(field("Configured tool template",tools));side.add(gap());
        side.add(connect);side.add(gap());
        calibrated.setText("<html>Physical contact tip matches<br>the configured TCP</html>");calibrated.setOpaque(false);calibrated.setFont(new Font("Dialog",Font.PLAIN,12));side.add(calibrated);
        side.add(wrapped("Position the tip using the lab procedure. Capture records its current position; it does not move to the mesh."));
        JPanel guiding=new JPanel(new GridLayout(1,2,6,0));guiding.setOpaque(false);guiding.add(guide);guiding.add(stop);stop.setForeground(new Color(170,30,30));side.add(guiding);side.add(guideStatus);side.add(gap());side.add(live);
        section(side,"2  Align using the rim");
        side.add(wrapped("Match A-D in the viewer to the real rim. +X points toward the faucet; B and D distinguish the two ends of the long axis. Capture at least three, preferably all four."));
        side.add(references);side.add(gap());side.add(captureRef);side.add(gap());side.add(alignment);
        section(side,"3  Check the bowl surface");
        side.add(field("Point label",label));side.add(gap());side.add(capturePoint);side.add(gap());side.add(metrics);
        side.add(wrapped("Cyan dots = measured surface points. Orange lines = shortest gaps to the bowl. Rim references are excluded from surface statistics."));
        section(side,"Session");side.add(field("Setup / probe notes",note));side.add(gap());
        JButton export=new JButton("Export CSV"),saveCopy=new JButton("Save survey copy..."),load=new JButton("Open saved survey"),fresh=new JButton("New survey");
        JPanel files=new JPanel(new GridLayout(0,1,0,5));files.setOpaque(false);files.add(export);files.add(saveCopy);files.add(load);files.add(fresh);side.add(files);side.add(Box.createVerticalGlue());
        for(Component child:side.getComponents())if(child instanceof JComponent)((JComponent)child).setAlignmentX(Component.LEFT_ALIGNMENT);
        JScrollPane sideScroll=new JScrollPane(side);sideScroll.setBorder(null);sideScroll.setHorizontalScrollBarPolicy(ScrollPaneConstants.HORIZONTAL_SCROLLBAR_NEVER);sideScroll.setPreferredSize(new Dimension(375,700));root.add(sideScroll,BorderLayout.WEST);
        JPanel center=new JPanel(new BorderLayout(0,8));center.setOpaque(false);
        JPanel viewControls=new JPanel(new FlowLayout(FlowLayout.LEFT,6,0));viewControls.setOpaque(false);viewControls.add(new JLabel("View:"));
        for(String view:new String[]{"3D","Top","X / Z","Y / Z"}){JButton b=new JButton(view);b.addActionListener(e->{canvas.view=view;canvas.repaint();});viewControls.add(b);}
        viewControls.add(new JLabel("Drag to rotate  |  wheel to zoom"));center.add(viewControls,BorderLayout.NORTH);center.add(canvas,BorderLayout.CENTER);
        table.setRowHeight(26);table.setSelectionMode(ListSelectionModel.SINGLE_SELECTION);table.setFillsViewportHeight(true);
        table.getColumnModel().getColumn(1).setPreferredWidth(180);
        table.getSelectionModel().addListSelectionListener(e->{canvas.selected=table.getSelectedRow();canvas.repaint();});
        JPanel lower=new JPanel(new BorderLayout(0,5));lower.setOpaque(false);JScrollPane data=new JScrollPane(table);data.setColumnHeaderView(table.getTableHeader());data.setPreferredSize(new Dimension(650,205));lower.add(data,BorderLayout.CENTER);
        JButton remove=new JButton("Remove selected point");remove.addActionListener(e->{int i=table.getSelectedRow();if(i>=0&&!inspecting&&!preview){session.points.remove(i);changed();}});
        lower.add(remove,BorderLayout.SOUTH);center.add(lower,BorderLayout.SOUTH);root.add(center,BorderLayout.CENTER);
        JPanel footer=new JPanel(new GridLayout(0,1,0,4));footer.setOpaque(false);footer.add(status);footer.add(saved);root.add(footer,BorderLayout.SOUTH);
        connect.addActionListener(e->connect());captureRef.addActionListener(e->capture(references.getSelectedIndex()));capturePoint.addActionListener(e->capture(-1));
        guide.addActionListener(e->startGuide());stop.addActionListener(e->{if(robot!=null)robot.stopGuiding();});calibrated.addActionListener(e->buttons());
        export.addActionListener(e->export());saveCopy.addActionListener(e->saveCopy());load.addActionListener(e->load());fresh.addActionListener(e->fresh());
        note.addActionListener(e->{if(!preview&&!inspecting){session.note=note.getText();persist();}});
        note.addFocusListener(new FocusAdapter(){@Override public void focusLost(FocusEvent e){if(!preview&&!inspecting&&sessionFile!=null){session.note=note.getText();persist();}}});
        if(preview)demo();refresh();return root;
    }
    private void show() {
        window=new JFrame("Task 15 - sink mesh comparison"+(preview?" [OFFLINE PREVIEW]":""));window.setContentPane(root);window.setDefaultCloseOperation(JFrame.DO_NOTHING_ON_CLOSE);
        window.setSize(1380,920);window.setMinimumSize(new Dimension(1080,760));window.setLocationByPlatform(true);
        window.addWindowListener(new WindowAdapter(){@Override public void windowClosing(WindowEvent e){close();}});window.setVisible(true);
        timer=new javax.swing.Timer(300,e->{
            buttons();if(robot!=null){guideStatus.setText(shorten(robot.guidingStatus(),48));guideStatus.setToolTipText(robot.guidingStatus());}
            if(reading.get()&&(System.nanoTime()-readStartedNanos)>2_000_000_000L)live.setText("SDK read pending; displayed values are stale");
            else if(lastReadNanos!=0)live.setText(liveText+"  ("+String.format(Locale.ROOT,"%.1f",(System.nanoTime()-lastReadNanos)/1e9)+" s ago)");
        });timer.start();
    }
    private boolean hasTool(String name){for(int i=0;i<tools.getItemCount();i++)if(name.equals(tools.getItemAt(i)))return true;return false;}
    private static List<String> toolNames() {
        List<String> names=new ArrayList<>();
        try(InputStream in=SurveyWindow.class.getResourceAsStream("/RoboticsAPI.data.xml")) {
            DocumentBuilderFactory f=DocumentBuilderFactory.newInstance();f.setFeature("http://apache.org/xml/features/disallow-doctype-decl",true);
            NodeList nodes=f.newDocumentBuilder().parse(in).getElementsByTagName("toolTemplate");
            for(int i=0;i<nodes.getLength();i++)names.add(nodes.item(i).getAttributes().getNamedItem("name").getNodeValue());
        }catch(Exception e){throw new IllegalStateException("Cannot read configured tool templates",e);}
        return names;
    }
    private void connect() {
        if(preview||robot!=null||connecting||inspecting)return;
        connecting=true;buttons();status.setText("Connecting to Sunrise; no motion requested...");String tool=(String)tools.getSelectedItem();
        worker("survey-connect",()->{
            SurveyRobot connected=factory.connect(tool);
            SwingUtilities.invokeLater(()->{robot=connected;connecting=false;session.hardware=robot.description();status.setText("Connected. Check the tool details, then position and capture a rim reference.");status.setToolTipText(robot.description());
                JOptionPane.showMessageDialog(window,wrap(robot.description(),95),"Connected tool / TCP",JOptionPane.INFORMATION_MESSAGE);buttons();});
        },()->{connecting=false;buttons();});
    }
    private void capture(int reference) {
        if(robot==null||preview||inspecting||!calibrated.isSelected()||!reading.compareAndSet(false,true))return;
        readStartedNanos=System.nanoTime();buttons();String name=reference>=0?LANDMARK_NAMES[reference]:label.getText().trim();
        if(name.isEmpty())name="P"+(session.points.stream().filter(p->p.reference<0).count()+1);final String pointName=name;
        status.setText("Reading a fresh TCP position for "+pointName+"...");
        worker("survey-capture",()->{
            SurveySession.Point point=robot.read(reference,pointName);
            // A slow RPC is not represented as a fresh contact measurement.
            if(point.readMillis>1500)throw new IOException("TCP/joint read took "+Math.round(point.readMillis)+" ms. Hold the tip still and capture again.");
            SwingUtilities.invokeLater(()->{
                session.add(point);reading.set(false);lastReadNanos=System.nanoTime();
                liveText=String.format(Locale.ROOT,"TCP: %.1f, %.1f, %.1f mm",point.pose[0],point.pose[1],point.pose[2]);live.setText(liveText);
                if(reference>=0)references.setSelectedIndex((reference+1)%4);else label.setText("P"+(session.points.stream().filter(p->p.reference<0).count()+1));
                changed();if(!dirty)status.setText("Captured "+pointName+". Reposition manually for the next point.");
            });
        },()->{reading.set(false);buttons();});
    }
    private void startGuide() {
        if(robot==null||robot.guiding()||preview||inspecting||!calibrated.isSelected())return;
        // The button is the explicit request for this motion; no extra automatic approach.
        try{robot.prepareGuiding();buttons();}catch(RuntimeException e){error(e);return;}
        worker("survey-guiding",()->robot.guide(),this::buttons);
    }
    private void changed(){session.note=note.getText();dirty=true;refresh();persist();}
    private void persist() {
        if(preview||inspecting)return;
        try {
            if(sessionFile==null){Path folder=Paths.get("data","mesh-surveys");Files.createDirectories(folder);folder=Files.createTempDirectory(folder,"survey-");Files.write(folder.resolve("bowl.obj"),mesh.bytes);
                for(String resource:new String[]{"RoboticsAPI.config.xml","RoboticsAPI.data.xml","StationSetup.cat"})try(InputStream in=SurveyWindow.class.getResourceAsStream("/"+resource)){if(in!=null)Files.copy(in,folder.resolve(resource));}
                sessionFile=folder.resolve("survey.properties");
            }
            session.save(sessionFile,mesh);session.exportCsv(sessionFile.resolveSibling("points.csv"),mesh);dirty=false;
            saved.setText("Saved: "+sessionFile.toAbsolutePath());saved.setToolTipText(sessionFile.toAbsolutePath().toString());
        }catch(Exception e){dirty=true;status.setText("SAVE FAILED - points remain in memory. Use Save survey copy to choose another folder.");saved.setText(e.toString());}
    }
    private void saveCopy() {
        if(preview){status.setText("Preview contains synthetic points. Use Export CSV if you want example data.");return;}
        JFileChooser chooser=new JFileChooser();chooser.setFileSelectionMode(JFileChooser.DIRECTORIES_ONLY);
        if(chooser.showSaveDialog(window)!=JFileChooser.APPROVE_OPTION)return;
        try {
            Path dir=Files.createTempDirectory(chooser.getSelectedFile().toPath(),"survey-");
            Files.write(dir.resolve("bowl.obj"),mesh.bytes);Path copy=dir.resolve("survey.properties");
            session.note=note.getText();session.save(copy,mesh);session.exportCsv(dir.resolve("points.csv"),mesh);
            // Preserve original configuration snapshots when recovering a failed output location.
            for(String resource:new String[]{"RoboticsAPI.config.xml","RoboticsAPI.data.xml","StationSetup.cat"}) {
                Path original=sessionFile==null?null:sessionFile.resolveSibling(resource);
                if(original!=null&&Files.isRegularFile(original))Files.copy(original,dir.resolve(resource));
                else if(!inspecting)try(InputStream in=SurveyWindow.class.getResourceAsStream("/"+resource)){if(in!=null)Files.copy(in,dir.resolve(resource));}
            }
            sessionFile=copy;dirty=false;saved.setText("Saved: "+copy.toAbsolutePath());status.setText("Survey copy saved.");
        }catch(Exception e){error(e);}
    }
    private void refresh() {
        try{fit=session.alignment();alignment.setText(String.format(Locale.ROOT,"Rim alignment RMS: %.2f mm",fit.rms));}
        catch(IllegalArgumentException e){fit=null;alignment.setText("Alignment: capture 3-4 rim references");alignment.setToolTipText(e.getMessage());}
        rows.setRowCount(0);double sum=0,max=0;int count=0;
        for(SurveySession.Point p:session.points) {
            String distance="--";
            if(fit!=null&&p.reference<0){double d=mesh.nearest(fit.inverse(p.xyz())).distance;distance=fmt(d);sum+=d*d;max=Math.max(max,d);count++;}
            rows.addRow(new Object[]{p.reference<0?"Surface":"Rim",p.name,fmt(p.pose[0]),fmt(p.pose[1]),fmt(p.pose[2]),distance});
        }
        metrics.setText(count==0?"<html>Surface gaps: waiting for<br>aligned check points</html>":String.format(Locale.ROOT,"<html>%d check points<br>RMS %.2f mm  |  max %.2f mm</html>",count,Math.sqrt(sum/count),max));
        buttons();canvas.repaint();
    }
    private void buttons() {
        boolean connected=robot!=null,canCapture=connected&&!preview&&!inspecting&&!closing&&calibrated.isSelected()&&!reading.get();
        connect.setEnabled(!preview&&!connected&&!connecting&&!inspecting&&!closing);tools.setEnabled(connect.isEnabled());
        captureRef.setEnabled(canCapture);capturePoint.setEnabled(canCapture&&fit!=null);
        guide.setEnabled(connected&&!preview&&!inspecting&&!closing&&calibrated.isSelected()&&!robot.guiding());stop.setEnabled(connected&&robot.guiding());
        calibrated.setEnabled(!preview&&!inspecting);note.setEditable(!preview&&!inspecting);
    }
    private void export() {
        JFileChooser chooser=new JFileChooser();chooser.setSelectedFile(new File(preview?"preview-points.csv":"sink-points.csv"));if(chooser.showSaveDialog(window)!=JFileChooser.APPROVE_OPTION)return;
        Path path=chooser.getSelectedFile().toPath();if(Files.exists(path)&&JOptionPane.showConfirmDialog(window,"Replace this CSV?","Export",JOptionPane.OK_CANCEL_OPTION)!=JOptionPane.OK_OPTION)return;
        try{session.exportCsv(path,mesh);status.setText("Exported "+path.toAbsolutePath());}catch(Exception e){error(e);}
    }
    private void load() {
        if(robot!=null||connecting||preview){status.setText("Open saved surveys in a fresh offline Task 15 window.");return;}
        JFileChooser chooser=new JFileChooser(new File("data/mesh-surveys"));chooser.setFileFilter(new javax.swing.filechooser.FileNameExtensionFilter("Task 15 survey","properties"));
        if(chooser.showOpenDialog(window)!=JFileChooser.APPROVE_OPTION)return;
        try{Path path=chooser.getSelectedFile().toPath();SurveySession loaded=SurveySession.load(path,mesh);session=loaded;sessionFile=path;inspecting=true;dirty=false;note.setText(session.note);refresh();saved.setText("Viewing saved survey: "+path.toAbsolutePath());status.setText("Saved survey opened for inspection. New survey starts a separate measurement.");}
        catch(Exception e){error(e);}
    }
    private void fresh() {
        if(preview||reading.get()||connecting||(robot!=null&&robot.guiding()))return;
        if(dirty){persist();if(dirty){status.setText("Resolve the save error before starting a new survey.");return;}}
        if(!session.points.isEmpty()&&JOptionPane.showConfirmDialog(window,"Start a new survey? Existing saved files are kept.","New survey",JOptionPane.OK_CANCEL_OPTION)!=JOptionPane.OK_OPTION)return;
        session=new SurveySession();session.hardware=robot==null?"":robot.description();sessionFile=null;inspecting=false;label.setText("P1");note.setText("");saved.setText("Each capture is saved automatically.");refresh();
    }
    private void close() {
        if(closing)return;
        if(robot!=null&&robot.guiding()){robot.stopGuiding();status.setText("Stop requested. Wait for guiding to finish; use the lab stop if it remains pending.");return;}
        if(connecting||reading.get()){status.setText("An SDK call is outstanding. Wait for its result before closing.");return;}
        if(dirty){persist();if(dirty){status.setText("Points are not saved. Resolve the save error before closing.");return;}}
        closing=true;buttons();
        worker("survey-close",()->{if(robot!=null)robot.close();SwingUtilities.invokeLater(()->{if(timer!=null)timer.stop();window.dispose();});},()->{closing=false;buttons();});
    }
    private interface Work{void run()throws Exception;}
    private void worker(String name,Work action,Runnable onFailure) {
        Thread t=new Thread(()->{try{action.run();}catch(Exception|LinkageError e){SwingUtilities.invokeLater(()->{onFailure.run();error(e);});}},name);t.setDaemon(true);t.start();
    }
    private void error(Throwable e){status.setText(shorten(e.getMessage()==null?e.toString():e.getMessage(),160));status.setToolTipText(e.toString());e.printStackTrace();}
    private static String fmt(double v){return String.format(Locale.ROOT,"%.2f",v);}
    private static String shorten(String s,int n){return s.length()>n?s.substring(0,n-3)+"...":s;}
    private static String wrap(String s,int n){return s.replace("; ",";\n");}
    private static Component gap(){return Box.createVerticalStrut(7);}
    private static JLabel wrapped(String text){JLabel l=new JLabel("<html><div style='width:250px'>"+text+"</div></html>");l.setBorder(new EmptyBorder(6,0,8,0));return l;}
    private static JPanel field(String title,JComponent c){JPanel p=new JPanel(new BorderLayout(0,4));p.setOpaque(false);p.add(new JLabel(title),BorderLayout.NORTH);p.add(c,BorderLayout.CENTER);p.setMaximumSize(new Dimension(355,58));return p;}
    private static void section(JPanel p,String title){p.add(Box.createVerticalStrut(15));JLabel l=new JLabel(title);l.setFont(new Font("Dialog",Font.BOLD,15));l.setBorder(new EmptyBorder(0,0,9,0));p.add(l);}

    private void demo() {
        session.hardware="SYNTHETIC PREVIEW - no hardware measurements";
        double angle=.3;double[][] r={{Math.cos(angle),-Math.sin(angle),0},{Math.sin(angle),Math.cos(angle),0},{0,0,1}};
        Transform t=new Transform(r,new double[]{550,10,400},0);
        for(int i=0;i<4;i++){double[] p=t.apply(LANDMARKS[i]);session.add(new SurveySession.Point(i,LANDMARK_NAMES[i],0,0,new double[]{p[0],p[1],p[2],0,0,0},new double[7]));}
        double[][] points={{-65,0,-122},{0,0,-119},{65,0,-116},{0,115,-127},{0,-115,-124},{160,0,-51}};
        for(int i=0;i<points.length;i++){double[] p=t.apply(points[i]);session.add(new SurveySession.Point(-1,"P"+(i+1),0,0,new double[]{p[0],p[1],p[2],0,0,0},new double[7]));}
        status.setText("PREVIEW ONLY - example dots demonstrate alignment and distance measurement.");saved.setText("Nothing saved. Launch without --preview to collect real measurements.");
    }

    private final class MeshCanvas extends JPanel {
        private String view="3D";
        private double azimuth=-.65,elevation=.65,zoom=1;
        private int lastX,lastY,selected=-1;
        MeshCanvas(){setPreferredSize(new Dimension(780,450));setBackground(new Color(20,30,43));
            MouseAdapter mouse=new MouseAdapter(){
                @Override public void mousePressed(MouseEvent e){lastX=e.getX();lastY=e.getY();}
                @Override public void mouseDragged(MouseEvent e){view="3D";azimuth+=(e.getX()-lastX)*.008;elevation=Math.max(-1.5,Math.min(1.5,elevation+(e.getY()-lastY)*.008));lastX=e.getX();lastY=e.getY();repaint();}
                @Override public void mouseWheelMoved(MouseWheelEvent e){zoom=Math.max(.35,Math.min(5,zoom*Math.pow(1.1,-e.getWheelRotation())));repaint();}
            };addMouseListener(mouse);addMouseMotionListener(mouse);addMouseWheelListener(mouse);
        }
        private double[] project(double[] p) {
            double x=p[0],y=p[1],z=p[2]+55;
            if(view.equals("Top"))return new double[]{y,x,z};
            if(view.equals("X / Z"))return new double[]{x,z,y};
            if(view.equals("Y / Z"))return new double[]{y,z,x};
            double u=Math.cos(azimuth)*x-Math.sin(azimuth)*y,v=Math.sin(azimuth)*x+Math.cos(azimuth)*y;
            return new double[]{u,-Math.sin(elevation)*v+Math.cos(elevation)*z,Math.cos(elevation)*v+Math.sin(elevation)*z};
        }
        private java.awt.Point screen(double[] p){double[] v=project(p);double s=Math.min(getWidth()/800.0,getHeight()/650.0)*zoom;return new java.awt.Point((int)(getWidth()*.5+v[0]*s),(int)(getHeight()*.51-v[1]*s));}
        @Override protected void paintComponent(Graphics graphics){super.paintComponent(graphics);Graphics2D g=(Graphics2D)graphics.create();g.setRenderingHint(RenderingHints.KEY_ANTIALIASING,RenderingHints.VALUE_ANTIALIAS_ON);
            List<double[][]> faces=new ArrayList<>(mesh.triangles);faces.sort(Comparator.comparingDouble(t->project(scale(SurveyGeometry.add(SurveyGeometry.add(t[0],t[1]),t[2]),1.0/3))[2]));
            for(double[][] t:faces){Polygon p=new Polygon();for(double[] v:t){java.awt.Point q=screen(v);p.addPoint(q.x,q.y);}g.setColor(new Color(65,84,100));g.fillPolygon(p);g.setColor(new Color(97,117,132));g.drawPolygon(p);}
            for(int i=0;i<4;i++){java.awt.Point p=screen(LANDMARKS[i]);g.setColor(new Color(255,195,94));g.fillOval(p.x-7,p.y-7,14,14);g.setFont(new Font("Dialog",Font.BOLD,15));g.drawString(""+(char)('A'+i),p.x+12,p.y-8);}
            if(fit!=null)for(int i=0;i<session.points.size();i++) {
                SurveySession.Point p=session.points.get(i);double[] local=fit.inverse(p.xyz());java.awt.Point q=screen(local);
                double[] target=p.reference>=0?LANDMARKS[p.reference]:mesh.nearest(local).point;java.awt.Point n=screen(target);
                g.setStroke(new BasicStroke(2));g.setColor(new Color(255,174,88));g.drawLine(q.x,q.y,n.x,n.y);
                g.setColor(p.reference>=0?new Color(255,212,133):new Color(78,225,222));int radius=i==selected?8:5;g.fillOval(q.x-radius,q.y-radius,radius*2,radius*2);
                if(p.reference<0){g.setFont(new Font("Dialog",Font.PLAIN,12));g.drawString(p.name,q.x+8,q.y-7);}
            }
            g.setColor(new Color(210,222,235));g.setFont(new Font("Dialog",Font.PLAIN,13));g.drawString("Bowl contact surface  /  600 x 460 mm  /  depth 125 mm",18,24);
            g.drawString("A: +X, faucet side   B: +Y   C: -X   D: -Y",18,getHeight()-38);
            g.drawString(fit==null?"Capture rim references to place measured dots in model coordinates.":"Model coordinates, mm. Gap = unsigned shortest distance to the bowl.",18,getHeight()-17);
            if(preview){g.setColor(new Color(255,195,94));g.drawString("SYNTHETIC PREVIEW",18,46);}g.dispose();
        }
    }
}
