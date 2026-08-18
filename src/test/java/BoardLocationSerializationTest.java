import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.awt.geom.AffineTransform;
import java.io.StringReader;
import java.io.StringWriter;

import org.junit.jupiter.api.Test;
import org.openpnp.model.BoardLocation;
import org.openpnp.model.PlacementsHolderLocation.PlacementsTransformStatus;
import org.simpleframework.xml.core.Persister;

public class BoardLocationSerializationTest {
    public static void main(String[] args) throws Exception {
        new BoardLocationSerializationTest().locallySetTransformSurvivesSerialization();
    }

    @Test
    public void locallySetTransformSurvivesSerialization() throws Exception {
        BoardLocation original = new BoardLocation();
        AffineTransform expected = new AffineTransform(
                -1.0012, 0.0041, 0.0037, 0.9989, 343.3141, 197.0702);
        original.setLocalToParentTransform(expected);
        original.setPlacementsTransformStatus(PlacementsTransformStatus.LocallySet);

        StringWriter xml = new StringWriter();
        Persister persister = new Persister();
        persister.write(original, xml);
        BoardLocation restored = persister.read(BoardLocation.class,
                new StringReader(xml.toString()));

        double[] expectedMatrix = new double[6];
        double[] restoredMatrix = new double[6];
        expected.getMatrix(expectedMatrix);
        restored.getLocalToParentTransform().getMatrix(restoredMatrix);
        assertArrayEquals(expectedMatrix, restoredMatrix, 1e-12);
        assertEquals(PlacementsTransformStatus.LocallySet,
                restored.getPlacementsTransformStatus());
    }
}
