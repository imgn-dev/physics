package be.imgn.physics.demo;

import be.imgn.physics.dynamics.World;
import java.awt.Color;
import java.awt.Dimension;
import java.awt.Graphics;
import java.awt.Graphics2D;
import java.awt.event.ActionEvent;
import java.awt.event.MouseAdapter;
import java.awt.event.MouseEvent;
import javax.swing.AbstractAction;
import javax.swing.JPanel;
import javax.swing.KeyStroke;
import javax.swing.Timer;

/** Shows a running scene, and lets the user control it with the keyboard and mouse. */
@SuppressWarnings({"checkstyle:MagicNumber", "serial"})
final class Viewer extends JPanel {

    private static final String HELP =
            "Click: drop shape   N: next scene   R: restart   Space: pause   S: single step" + "   C: contacts";
    private static final double TIMESTEP = 1 / 60.0;

    /** Limits how much a slow computer tries to catch up, or it would fall further behind each frame. */
    private static final double MAX_FRAME_TIME = 0.1;

    private int sceneIndex;
    private World world = Scene.ALL.getFirst().create();
    private boolean paused;
    private boolean showContacts;
    private int dropped;
    private long lastTime = System.nanoTime();
    private double pendingTime;

    Viewer() {
        setPreferredSize(new Dimension(1200, 800));
        bind("SPACE", () -> paused = !paused);
        bind("C", () -> showContacts = !showContacts);
        bind("S", () -> world.step());
        bind("R", () -> show(sceneIndex));
        bind("N", () -> show((sceneIndex + 1) % Scene.ALL.size()));
        addMouseListener(new MouseAdapter() {
            @Override
            public void mousePressed(MouseEvent event) {
                float x = Renderer.worldX(event.getX(), getWidth(), getHeight());
                float y = Renderer.worldY(event.getY(), getWidth(), getHeight());
                Scene.drop(world, dropped, x, y);
                dropped++;
                repaint();
            }
        });
    }

    void start() {
        lastTime = System.nanoTime();
        new Timer(8, _ -> advance()).start();
    }

    @Override
    protected void paintComponent(Graphics graphics) {
        Renderer.render(world, (Graphics2D) graphics, getWidth(), getHeight(), showContacts);
        graphics.setColor(Color.DARK_GRAY);
        graphics.drawString(Scene.ALL.get(sceneIndex).title() + (paused ? " (paused)" : ""), 30, 25);
        graphics.drawString(HELP, 30, 45);
    }

    /** Runs as many fixed steps as fit in the time since the last call. */
    private void advance() {
        long now = System.nanoTime();
        pendingTime += Math.min((now - lastTime) * 1e-9, MAX_FRAME_TIME);
        lastTime = now;
        while (pendingTime >= TIMESTEP) {
            pendingTime -= TIMESTEP;
            if (!paused) {
                world.step();
            }
        }
        repaint();
    }

    private void show(int index) {
        sceneIndex = index;
        world = Scene.ALL.get(index).create();
    }

    private void bind(String key, Runnable action) {
        getInputMap(WHEN_IN_FOCUSED_WINDOW).put(KeyStroke.getKeyStroke(key), key);
        getActionMap().put(key, new AbstractAction() {
            @Override
            public void actionPerformed(ActionEvent event) {
                action.run();
                repaint();
            }
        });
    }
}
