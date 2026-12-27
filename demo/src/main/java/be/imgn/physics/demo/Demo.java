package be.imgn.physics.demo;

import javax.swing.JFrame;
import javax.swing.SwingUtilities;
import javax.swing.WindowConstants;

/** Opens a window with the demo scenes. */
public final class Demo {

    private Demo() {}

    static void main() {
        SwingUtilities.invokeLater(Demo::open);
    }

    private static void open() {
        JFrame frame = new JFrame("Physics demo");
        Viewer viewer = new Viewer();
        frame.setDefaultCloseOperation(WindowConstants.EXIT_ON_CLOSE);
        frame.add(viewer);
        frame.pack();
        frame.setLocationRelativeTo(null);
        frame.setVisible(true);
        viewer.start();
    }
}
