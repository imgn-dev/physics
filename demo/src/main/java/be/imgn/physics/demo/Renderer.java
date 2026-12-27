package be.imgn.physics.demo;

import be.imgn.physics.dynamics.BodyType;
import be.imgn.physics.dynamics.DebugDraw;
import be.imgn.physics.dynamics.World;
import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.Shape;
import java.awt.geom.Ellipse2D;
import java.awt.geom.Line2D;
import java.awt.geom.Path2D;
import java.awt.geom.Rectangle2D;

/** Draws a world, scaled to fit all scenes in the available space. */
@SuppressWarnings("checkstyle:MagicNumber")
final class Renderer implements DebugDraw {

    private static final double VIEW_WIDTH = 24;
    private static final double VIEW_HEIGHT = 16;
    private static final double VIEW_BOTTOM = -1;

    private static final Color BACKGROUND = new Color(0xFAFAF7);
    private static final Color OUTLINE = new Color(0x2B3A42);
    private static final Color AWAKE_FILL = new Color(0x9CC5D9);
    private static final Color ASLEEP_FILL = new Color(0xDDE6EA);
    private static final Color STATIC_FILL = new Color(0xC9C9C2);
    private static final Color JOINT = new Color(0x2F7D5B);
    private static final Color CONTACT = new Color(0xC8402F);

    private final Graphics2D graphics;
    private final boolean showContacts;

    private Renderer(Graphics2D graphics, boolean showContacts) {
        this.graphics = graphics;
        this.showContacts = showContacts;
    }

    static void render(World world, Graphics2D target, int width, int height, boolean showContacts) {
        target.setColor(BACKGROUND);
        target.fillRect(0, 0, width, height);
        Graphics2D graphics = (Graphics2D) target.create();
        double scale = scale(width, height);
        graphics.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
        graphics.setRenderingHint(RenderingHints.KEY_STROKE_CONTROL, RenderingHints.VALUE_STROKE_PURE);
        graphics.translate(width / 2.0, height + VIEW_BOTTOM * scale);
        graphics.scale(scale, -scale);
        graphics.setStroke(new BasicStroke((float) (1.5 / scale)));
        world.debugDraw(new Renderer(graphics, showContacts));
        graphics.dispose();
    }

    /** Converts a horizontal position in the view to world coordinates. */
    static float worldX(int x, int width, int height) {
        return (float) ((x - width / 2.0) / scale(width, height));
    }

    /** Converts a vertical position in the view to world coordinates. */
    static float worldY(int y, int width, int height) {
        return (float) ((height - y) / scale(width, height) + VIEW_BOTTOM);
    }

    private static double scale(int width, int height) {
        return Math.min(width / VIEW_WIDTH, height / VIEW_HEIGHT);
    }

    @Override
    public void circle(BodyType type, boolean awake, float x, float y, float radius, float angle) {
        draw(type, awake, new Ellipse2D.Double(x - radius, y - radius, 2 * radius, 2 * radius));
        // Shows the rotation.
        graphics.draw(new Line2D.Double(x, y, x + radius * Math.cos(angle), y + radius * Math.sin(angle)));
    }

    @Override
    public void capsule(BodyType type, boolean awake, float x1, float y1, float x2, float y2, float radius) {
        double angle = Math.atan2(y2 - y1, x2 - x1);
        double nx = -Math.sin(angle) * radius;
        double ny = Math.cos(angle) * radius;
        // The control points approximate each half circle with one Bezier curve.
        double tx = ny * 4 / 3;
        double ty = -nx * 4 / 3;
        Path2D path = new Path2D.Double();
        path.moveTo(x1 + nx, y1 + ny);
        path.curveTo(x1 + nx - tx, y1 + ny - ty, x1 - nx - tx, y1 - ny - ty, x1 - nx, y1 - ny);
        path.lineTo(x2 - nx, y2 - ny);
        path.curveTo(x2 - nx + tx, y2 - ny + ty, x2 + nx + tx, y2 + ny + ty, x2 + nx, y2 + ny);
        path.closePath();
        draw(type, awake, path);
    }

    @Override
    public void polygon(BodyType type, boolean awake, float[] xs, float[] ys, int count) {
        Path2D path = new Path2D.Double();
        path.moveTo(xs[0], ys[0]);
        for (int i = 1; i < count; i++) {
            path.lineTo(xs[i], ys[i]);
        }
        path.closePath();
        draw(type, awake, path);
    }

    @Override
    public void joint(float x1, float y1, float x2, float y2) {
        graphics.setColor(JOINT);
        graphics.draw(new Line2D.Double(x1, y1, x2, y2));
        graphics.fill(new Ellipse2D.Double(x1 - 0.08, y1 - 0.08, 0.16, 0.16));
        graphics.fill(new Ellipse2D.Double(x2 - 0.08, y2 - 0.08, 0.16, 0.16));
    }

    @Override
    public void contact(float x, float y, float normalX, float normalY) {
        if (showContacts) {
            graphics.setColor(CONTACT);
            graphics.fill(new Rectangle2D.Double(x - 0.05, y - 0.05, 0.1, 0.1));
            graphics.draw(new Line2D.Double(x, y, x + 0.3 * normalX, y + 0.3 * normalY));
        }
    }

    private void draw(BodyType type, boolean awake, Shape shape) {
        if (type == BodyType.STATIC) {
            graphics.setColor(STATIC_FILL);
        } else {
            graphics.setColor(awake ? AWAKE_FILL : ASLEEP_FILL);
        }
        graphics.fill(shape);
        graphics.setColor(OUTLINE);
        graphics.draw(shape);
    }
}
