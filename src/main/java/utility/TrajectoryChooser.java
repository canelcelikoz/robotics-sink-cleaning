package utility;

import java.awt.BorderLayout;
import java.awt.FlowLayout;
import java.awt.event.MouseAdapter;
import java.awt.event.MouseEvent;
import java.io.File;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.Date;
import java.util.List;

import javax.swing.DefaultListModel;
import javax.swing.JButton;
import javax.swing.JDialog;
import javax.swing.JLabel;
import javax.swing.JList;
import javax.swing.JPanel;
import javax.swing.JScrollPane;
import javax.swing.ListSelectionModel;
import javax.swing.WindowConstants;

/**
 * Small dialog that lists all recorded trajectory JSON files (newest first) and lets the user pick one.
 */
public class TrajectoryChooser {

    public static final String DIR = DataHandler.DataPath + "/trajectories";

    private File selected = null;

    /** Returns all .json files in the trajectory folder, newest first. */
    public static List<File> listTrajectories() {
        File dir = new File(DIR);
        File[] files = dir.listFiles();
        List<File> result = new ArrayList<File>();
        if (files == null)
            return result;
        for (File f : files) {
            if (f.isFile() && f.getName().toLowerCase().endsWith(".json"))
                result.add(f);
        }
        Collections_sortNewestFirst(result);
        return result;
    }

    private static void Collections_sortNewestFirst(List<File> files) {
        File[] arr = files.toArray(new File[files.size()]);
        Arrays.sort(arr, new Comparator<File>() {
            @Override
            public int compare(File a, File b) {
                int c = Long.compare(b.lastModified(), a.lastModified());
                return c != 0 ? c : b.getName().compareTo(a.getName());
            }
        });
        files.clear();
        files.addAll(Arrays.asList(arr));
    }

    /**
     * Shows the dialog and blocks until the user decides.
     *
     * @return the chosen file, or null if the user cancelled / no file exists
     */
    public File choose() {
        final List<File> files = listTrajectories();
        if (files.isEmpty()) {
            System.err.println("No trajectory files found in '" + DIR + "'. Record one with Task_09 first.");
            return null;
        }

        final SimpleDateFormat fmt = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss");
        final DefaultListModel<String> model = new DefaultListModel<String>();
        for (File f : files) {
            model.addElement(f.getName() + "     (" + fmt.format(new Date(f.lastModified())) + ")");
        }

        final JDialog dialog = new JDialog();
        dialog.setTitle("Select trajectory");
        dialog.setModal(true);
        dialog.setAlwaysOnTop(true);
        dialog.setDefaultCloseOperation(WindowConstants.DISPOSE_ON_CLOSE);
        dialog.setSize(520, 360);
        dialog.setLocationRelativeTo(null);

        final JList<String> list = new JList<String>(model);
        list.setSelectionMode(ListSelectionModel.SINGLE_SELECTION);
        list.setSelectedIndex(0); // newest

        final JButton ok = new JButton("Start with selected");
        final JButton cancel = new JButton("Cancel");

        ok.addActionListener(new java.awt.event.ActionListener() {
            @Override
            public void actionPerformed(java.awt.event.ActionEvent e) {
                int i = list.getSelectedIndex();
                if (i >= 0)
                    selected = files.get(i);
                dialog.dispose();
            }
        });
        cancel.addActionListener(new java.awt.event.ActionListener() {
            @Override
            public void actionPerformed(java.awt.event.ActionEvent e) {
                selected = null;
                dialog.dispose();
            }
        });
        list.addMouseListener(new MouseAdapter() {
            @Override
            public void mouseClicked(MouseEvent e) {
                if (e.getClickCount() == 2)
                    ok.doClick();
            }
        });

        JPanel buttons = new JPanel(new FlowLayout(FlowLayout.RIGHT));
        buttons.add(cancel);
        buttons.add(ok);

        dialog.setLayout(new BorderLayout());
        dialog.add(new JLabel("  Recorded trajectories (newest first):"), BorderLayout.NORTH);
        dialog.add(new JScrollPane(list), BorderLayout.CENTER);
        dialog.add(buttons, BorderLayout.SOUTH);

        dialog.setVisible(true); // blocks (modal)
        return selected;
    }
}