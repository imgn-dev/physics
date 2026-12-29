package be.imgn.physics.docs;

import static java.nio.charset.StandardCharsets.UTF_8;
import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.assertThatIllegalStateException;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class SiteGeneratorTest {

    @TempDir
    Path directory;

    private Path markdown;
    private Path theme;
    private Path output;

    @BeforeEach
    void createTheme() throws IOException {
        markdown = Files.createDirectories(directory.resolve("markdown"));
        theme = Files.createDirectories(directory.resolve("theme"));
        output = directory.resolve("output");
        write(theme.resolve("template.html"), "<title>{{title}}</title>\n<nav>{{navigation}}</nav>\n{{content}}");
        write(theme.resolve("style.css"), "body {}");
    }

    @Test
    void writesEachPageInTheTemplate() throws IOException {
        page("index.md", "# Physics\n\nA Java library.");
        page("worlds.md", "# Worlds & more\n\nExtensions.");
        pages("index.md", "worlds.md");

        SiteGenerator.generate(markdown, theme, output);

        assertThat(output.resolve("index.html"))
                .content(UTF_8)
                .contains("<title>Physics</title>")
                .contains("<li><a href=\"index.html\" aria-current=\"page\">Physics</a></li>\n"
                        + "<li><a href=\"worlds.html\">Worlds &amp; more</a></li>")
                .contains("<p>A Java library.</p>");
        assertThat(output.resolve("worlds.html"))
                .content(UTF_8)
                .contains("<title>Worlds &amp; more · Physics</title>")
                .contains("<li><a href=\"worlds.html\" aria-current=\"page\">");
        assertThat(output.resolve("style.css")).hasContent("body {}");
        assertThat(output.resolve("template.html")).doesNotExist();
    }

    @Test
    void identifiesHeadingsAsGitHubDoes() throws IOException {
        page("index.md", "# Physics\n\n## Splitting `text`, fast!\n\n## Splitting `text`, fast!\n\n### Über_alles\n");
        pages("index.md");

        SiteGenerator.generate(markdown, theme, output);

        assertThat(output.resolve("index.html"))
                .content(UTF_8)
                .contains("<h1 id=\"physics\">Physics</h1>")
                .contains("<h2 id=\"splitting-text-fast\">")
                .contains("<h2 id=\"splitting-text-fast-1\">")
                .contains("<h3 id=\"über_alles\">");
    }

    @Test
    void resolvesLinks() throws IOException {
        page("index.md", """
                # Physics

                [Worlds](worlds.md), [bodies](worlds.md#bodies), [above](#physics), \
                [web](https://example.com/a.md), [World](api:be.imgn.physics.dynamics.World), \
                [Polygon](api:be.imgn.physics.geometry.Polygon)
                """);
        page("worlds.md", "# Worlds\n\n## Bodies\n");
        pages("index.md", "worlds.md");

        SiteGenerator.generate(markdown, theme, output);

        assertThat(output.resolve("index.html"))
                .content(UTF_8)
                .contains("<a href=\"worlds.html\">Worlds</a>")
                .contains("<a href=\"worlds.html#bodies\">bodies</a>")
                .contains("<a href=\"#physics\">above</a>")
                .contains("<a href=\"https://example.com/a.md\">web</a>")
                .contains("<a href=\"api/latest/be.imgn.physics/be/imgn/physics/dynamics/World.html\">World</a>")
                .contains("<a href=\"api/latest/be.imgn.physics/be/imgn/physics/geometry/Polygon.html\">");
    }

    @Test
    void reportsEveryProblem() throws IOException {
        page("index.md", """
                # Physics

                [a](missing.md) [b](worlds.md#nowhere) [c](#nowhere) [d](other.txt)
                [e](api:be.imgn.physics.dynamics.Nothing) [f](api:java.lang.String)
                [g](api:be.imgn.physics.math.Vectors)
                ![h](picture.png)
                """);
        page("worlds.md", "No title.");
        page("unlisted.md", "# Unlisted");
        pages("index.md", "worlds.md", "worlds.md", "absent.md", "notes.txt");

        assertThatIllegalStateException()
                .isThrownBy(() -> SiteGenerator.generate(markdown, theme, output))
                .withMessage("""
                        The guide has problems:
                          worlds.md: no level-1 heading for the title
                          pages.txt: worlds.md is listed twice
                          pages.txt: no page absent.md
                          pages.txt: no page notes.txt
                          unlisted.md: not listed in pages.txt
                          index.md: broken link to missing.md
                          index.md: no heading nowhere in worlds.md
                          index.md: no heading nowhere in index.md
                          index.md: broken link to other.txt
                          index.md: no API documentation for be.imgn.physics.dynamics.Nothing
                          index.md: no API documentation for java.lang.String
                          index.md: no API documentation for be.imgn.physics.math.Vectors
                          index.md: images are not supported: picture.png""");
        assertThat(output).doesNotExist();
    }

    @Test
    void reportsRawHtml() throws IOException {
        page("index.md", """
                # Physics

                <div class="note">
                Raw.
                </div>

                Some <b>bold</b> text.

                ```html
                <div>In a code block.</div>
                ```

                In code: `<b>`.
                """);
        pages("index.md");

        assertThatIllegalStateException()
                .isThrownBy(() -> SiteGenerator.generate(markdown, theme, output))
                .withMessage("""
                        The guide has problems:
                          index.md: HTML is not supported: <div class="note">
                          index.md: HTML is not supported: <b>
                          index.md: HTML is not supported: </b>""");
    }

    @Test
    void copiesTheThemeWithItsDirectories() throws IOException {
        write(Files.createDirectories(theme.resolve("fonts/latin")).resolve("text.woff2"), "font");
        page("index.md", "# Physics");
        pages("index.md");

        SiteGenerator.generate(markdown, theme, output);

        assertThat(output.resolve("fonts/latin/text.woff2")).hasContent("font");
        assertThat(output.resolve("style.css")).hasContent("body {}");
    }

    @Test
    void requiresAHomePage() throws IOException {
        page("worlds.md", "# Worlds");
        pages("worlds.md");

        assertThatIllegalStateException()
                .isThrownBy(() -> SiteGenerator.generate(markdown, theme, output))
                .withMessage("The guide has problems:\n  pages.txt: no index.md");
    }

    private void page(String name, String content) throws IOException {
        write(markdown.resolve(name), content);
    }

    private void pages(String... names) throws IOException {
        write(markdown.resolve("pages.txt"), "# The pages, in order\n\n" + String.join("\n", names) + "\n");
    }

    private static void write(Path file, String content) throws IOException {
        Files.writeString(file, content, UTF_8);
    }
}
