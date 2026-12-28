package be.imgn.physics;

import static com.tngtech.archunit.lang.syntax.ArchRuleDefinition.noClasses;
import static com.tngtech.archunit.library.Architectures.layeredArchitecture;
import static org.assertj.core.api.Assertions.assertThat;

import com.tngtech.archunit.core.domain.JavaClasses;
import com.tngtech.archunit.core.importer.ClassFileImporter;
import com.tngtech.archunit.core.importer.ImportOption.DoNotIncludeTests;
import org.junit.jupiter.api.Test;

/** Enforces that dependencies between packages point one way only. */
class ArchitectureTest {

    // Layers are optional because later milestones add them; the rule already covers them.
    @Test
    void dependenciesPointOneWay() {
        JavaClasses classes = new ClassFileImporter()
                .withImportOption(new DoNotIncludeTests())
                .importPackages("be.imgn.physics");
        assertThat(classes).isNotEmpty();

        layeredArchitecture()
                .consideringOnlyDependenciesInLayers()
                .withOptionalLayers(true)
                .layer("math")
                .definedBy("be.imgn.physics.math..")
                .layer("geometry")
                .definedBy("be.imgn.physics.geometry..")
                .layer("simd")
                .definedBy("be.imgn.physics.simd..")
                .layer("collision")
                .definedBy("be.imgn.physics.collision..")
                .layer("dynamics")
                .definedBy("be.imgn.physics.dynamics..")
                .whereLayer("dynamics")
                .mayNotBeAccessedByAnyLayer()
                .whereLayer("collision")
                .mayOnlyBeAccessedByLayers("dynamics")
                .whereLayer("simd")
                .mayOnlyBeAccessedByLayers("dynamics")
                .whereLayer("geometry")
                .mayOnlyBeAccessedByLayers("collision", "dynamics")
                .check(classes);
    }

    @Test
    void onlyOneClassNeedsTheVectorApi() {
        JavaClasses classes = new ClassFileImporter()
                .withImportOption(new DoNotIncludeTests())
                .importPackages("be.imgn.physics");

        noClasses()
                .that()
                .doNotHaveSimpleName("VectorContactKernel")
                .should()
                .dependOnClassesThat()
                .resideInAPackage("jdk.incubator..")
                .check(classes);
    }
}
