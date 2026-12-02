package sinkcleaning.probing;

import java.awt.*;
import java.awt.event.*;
import javax.swing.*;

/** Modeless controls; capture consumes the next sampler read and fitting runs off the UI thread. */
public final class TcpCalibrationDialog extends JDialog {
    private final Timer timer;

    public TcpCalibrationDialog(JFrame owner, TcpCalibrationSession session, Runnable onClose) {
        super(owner, "Probe-ball TCP calibration", false);
        setDefaultCloseOperation(DO_NOTHING_ON_CLOSE);
        setLayout(new BorderLayout(10, 10));
        JPanel heading = new JPanel(new GridLayout(0, 1, 0, 8));
        heading.setBorder(BorderFactory.createEmptyBorder(12, 12, 0, 12));
        heading.add(new JLabel("Keep the ball seated at ONE fixed point while changing the tool orientation."));
        heading.add(new JLabel("Use the existing guiding session. Hold still before each capture."));
        JLabel progress = new JLabel();
        heading.add(progress);
        add(heading, BorderLayout.NORTH);
        JTextArea details = new JTextArea(14, 72);
        details.setEditable(false); details.setLineWrap(true); details.setWrapStyleWord(true);
        add(new JScrollPane(details), BorderLayout.CENTER);
        JPanel buttons = new JPanel(new FlowLayout());
        JButton capture = new JButton("Capture pose");
        JButton undo = new JButton("Undo last");
        JButton reset = new JButton("New calibration");
        JButton fit = new JButton("Calculate offsets");
        JButton close = new JButton("Back to probing");
        for (JButton button : new JButton[] {capture, undo, reset, fit, close}) buttons.add(button);
        add(buttons, BorderLayout.SOUTH);
        capture.addActionListener(e -> session.requestCapture(System.nanoTime()));
        undo.addActionListener(e -> session.undo());
        reset.addActionListener(e -> session.reset());
        fit.addActionListener(e -> session.calculate());
        Runnable refresh = () -> {
            session.expire(System.nanoTime());
            int count = session.count();
            progress.setText(count == 6 ? "6/6 poses saved — calculate offsets or undo a capture."
                    : "Next: pose " + (count + 1) + "/6 — " + TcpCalibrationSession.ORIENTATIONS[count]);
            capture.setEnabled(count < 6 && !session.pending() && !session.fitting());
            capture.setText(session.pending() ? "Waiting for pose..." : "Capture pose " + Math.min(count + 1, 6) + "/6");
            undo.setEnabled(count > 0 && !session.fitting());
            reset.setEnabled(!session.fitting());
            fit.setEnabled(count == 6 && !session.pending() && !session.fitting());
            String text = session.message() + "\n\n" + session.result()
                    + (session.folder() == null ? "" : "\n\nCapture folder: " + session.folder());
            if (!details.getText().equals(text)) { details.setText(text); details.setCaretPosition(0); }
        };
        timer = new Timer(150, e -> refresh.run());
        Runnable hide = () -> {
            session.cancelPending(); timer.stop(); dispose(); onClose.run();
        };
        close.addActionListener(e -> hide.run());
        addWindowListener(new WindowAdapter() {
            @Override public void windowClosing(WindowEvent event) { hide.run(); }
        });
        refresh.run(); pack(); setLocationRelativeTo(owner); timer.start();
    }
}
