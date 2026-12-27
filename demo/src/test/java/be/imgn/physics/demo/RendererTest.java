package be.imgn.physics.demo;

import static org.assertj.core.api.Assertions.assertThat;

import be.imgn.physics.dynamics.World;
import java.awt.Graphics2D;
import java.awt.image.BufferedImage;
import java.io.File;
import java.io.IOException;
import java.util.HashSet;
import java.util.Set;
import javax.imageio.ImageIO;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.FieldSource;

class RendererTest {

    /** Also saves an image of each scene under target, to look at without a display. */
    @ParameterizedTest
    @FieldSource("be.imgn.physics.demo.Scene#ALL")
    void rendersSceneAfterTwoSeconds(Scene scene) throws IOException {
        World world = scene.create();
        for (int i = 0; i < 120; i++) {
            world.step();
        }
        BufferedImage image = new BufferedImage(1200, 800, BufferedImage.TYPE_INT_RGB);
        Graphics2D graphics = image.createGraphics();
        Renderer.render(world, graphics, image.getWidth(), image.getHeight(), true);
        graphics.dispose();
        ImageIO.write(image, "png", new File("target/" + scene.title() + ".png"));

        Set<Integer> colors = new HashSet<>();
        for (int x = 0; x < image.getWidth(); x += 5) {
            for (int y = 0; y < image.getHeight(); y += 5) {
                colors.add(image.getRGB(x, y));
            }
        }
        // Background, static and dynamic shapes at least.
        assertThat(colors).hasSizeGreaterThan(3);
    }
}
