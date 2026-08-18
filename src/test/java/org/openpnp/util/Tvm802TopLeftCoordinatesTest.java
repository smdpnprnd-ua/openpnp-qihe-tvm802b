package org.openpnp.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.awt.geom.AffineTransform;
import java.awt.geom.Point2D;

import org.junit.jupiter.api.Test;
import org.openpnp.model.Board;
import org.openpnp.model.BoardLocation;
import org.openpnp.model.LengthUnit;
import org.openpnp.model.Location;
import org.openpnp.model.Panel;
import org.openpnp.model.PanelLocation;

public class Tvm802TopLeftCoordinatesTest {
    private static final double EPSILON = 1e-9;

    @Test
    public void singleBoardGrowsRightAndDownFromPhysicalTopLeft() {
        Board definition = new Board();
        definition.setDimensions(new Location(LengthUnit.Millimeters, 25.27, 9.90, 1.6, 0));
        BoardLocation board = new BoardLocation(definition);
        board.setLocation(new Location(LengthUnit.Millimeters, 342.288, 70.127, 0, 0));

        AffineTransform transform =
                Utils2D.getDefaultBoardPlacementLocationTransform(board, true);
        Point2D result = transform.transform(new Point2D.Double(16.38, 3.56), null);

        assertEquals(325.908, result.getX(), EPSILON);
        assertEquals(76.467, result.getY(), EPSILON);
        assertEquals(1.0, transform.getDeterminant(), EPSILON);
    }

    @Test
    public void panelReflectionIsAppliedOnceForChildrenAndPlacements() {
        Panel definition = new Panel();
        definition.setDimensions(new Location(LengthUnit.Millimeters, 101.08, 99.0, 1.6, 0));
        PanelLocation panel = new PanelLocation(definition);
        panel.setLocation(new Location(LengthUnit.Millimeters, 342.288, 70.127, 0, 0));
        AffineTransform panelTransform =
                Utils2D.getDefaultBoardPlacementLocationTransform(panel, true, false);

        BoardLocation child = new BoardLocation(new Board());
        child.setLocation(new Location(LengthUnit.Millimeters, 25.27, 9.90, 0, 0));
        AffineTransform childTransform =
                Utils2D.getDefaultBoardPlacementLocationTransform(child, false, true);

        AffineTransform globalTransform = new AffineTransform(childTransform);
        globalTransform.preConcatenate(panelTransform);
        Point2D childOrigin = globalTransform.transform(new Point2D.Double(0, 0), null);
        Point2D placement = globalTransform.transform(new Point2D.Double(16.38, 3.56), null);

        assertEquals(317.018, childOrigin.getX(), EPSILON);
        assertEquals(89.927, childOrigin.getY(), EPSILON);
        assertEquals(300.638, placement.getX(), EPSILON);
        assertEquals(86.367, placement.getY(), EPSILON);
    }
}
