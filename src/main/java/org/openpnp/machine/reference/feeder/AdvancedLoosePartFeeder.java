/*
 * Copyright (C) 2011 Jason von Nieda <jason@vonnieda.org>
 * 
 * This file is part of OpenPnP.
 * 
 * OpenPnP is free software: you can redistribute it and/or modify it under the terms of the GNU
 * General Public License as published by the Free Software Foundation, either version 3 of the
 * License, or (at your option) any later version.
 * 
 * OpenPnP is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
 * the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General
 * Public License for more details.
 * 
 * You should have received a copy of the GNU General Public License along with OpenPnP. If not, see
 * <http://www.gnu.org/licenses/>.
 * 
 * For more information about OpenPnP visit http://openpnp.org
 */

package org.openpnp.machine.reference.feeder;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import javax.swing.Action;

import org.apache.commons.io.IOUtils;
import org.opencv.core.Mat;
import org.opencv.core.RotatedRect;
import org.opencv.imgproc.Imgproc;
import org.openpnp.gui.MainFrame;
import org.openpnp.gui.support.PropertySheetWizardAdapter;
import org.openpnp.gui.support.Wizard;
import org.openpnp.machine.reference.ReferenceFeeder;
import org.openpnp.machine.reference.feeder.wizards.AdvancedLoosePartFeederConfigurationWizard;
import org.openpnp.model.LengthUnit;
import org.openpnp.model.Location;
import org.openpnp.spi.Camera;
import org.openpnp.spi.MotionPlanner.CompletionType;
import org.openpnp.spi.Nozzle;
import org.openpnp.spi.PropertySheetHolder;
import org.openpnp.util.MovableUtils;
import org.openpnp.util.OpenCvUtils;
import org.openpnp.util.VisionUtils;
import org.openpnp.vision.pipeline.CvPipeline;
import org.pmw.tinylog.Logger;
import org.simpleframework.xml.Element;

public class AdvancedLoosePartFeeder extends ReferenceFeeder {

    private static final int MAX_REFINEMENT_PASSES = 3;
    private static final double MAX_TRACKING_JUMP_MM = 1.25;
    private static final double MAX_FINAL_RESIDUAL_MM = 0.15;
    private static final String REFINEMENT_RECTS_STAGE_NAME = "8";
    private static final String CAPTURE_STAGE_NAME = "0";
    private static final double LED0805_FACE_DOWN_DARK_FRACTION = 0.12;

    @Element(required = false)
    private CvPipeline pipeline = createDefaultPipeline();

    @Element(required = false)
    private CvPipeline trainingPipeline = createDefaultTrainingPipeline();

    private Location pickLocation;

    @Override
    public Location getPickLocation() throws Exception {
        return pickLocation == null ? location : pickLocation;
    }

    @Override
    public void feed(Nozzle nozzle) throws Exception {
        // Select the initial target from the configured overview location.
        Logger.info("LOOSE-PART feed start: feeder={}, overview={}", getName(), location);
        Location candidate = locateFeederPart(nozzle, location, false, null);
        if (candidate == null) {
            Logger.warn("LOOSE-PART no acceptable part found: feeder={}", getName());
            throw new Exception("Feeder " + getName() + ": No parts found.");
        }

        // Refine the selected target, but never allow the pipeline to hop to another loose part.
        // A small discrepancy is expected on the first correction due to mechanical backlash and
        // camera calibration residuals. Neighbouring 0805 parts have centers farther apart than
        // MAX_TRACKING_JUMP_MM unless they touch, in which case the contour filter rejects them.
        boolean converged = false;
        double lockedRotation = candidate.getRotation();
        for (int pass = 1; pass <= MAX_REFINEMENT_PASSES; pass++) {
            Location refined = locateFeederPart(nozzle, candidate, true, lockedRotation);
            if (refined == null) {
                pickLocation = null;
                Logger.warn("LOOSE-PART target lost: feeder={}, pass={}, previous={}",
                        getName(), pass, candidate);
                throw new Exception("Feeder " + getName()
                        + ": Selected part was lost during position refinement.");
            }

            double residualMm = candidate.convertToUnits(LengthUnit.Millimeters)
                    .getLinearDistanceTo(refined.convertToUnits(LengthUnit.Millimeters));
            Logger.info(
                    "LOOSE-PART refinement: feeder={}, pass={}, residualMm={}, previous={}, refined={}",
                    getName(), pass, residualMm, candidate, refined);

            if (residualMm > MAX_TRACKING_JUMP_MM) {
                Logger.warn(
                        "LOOSE-PART target switch rejected; keeping previous target: feeder={}, pass={}, jumpMm={}, limitMm={}, pick={}",
                        getName(), pass, residualMm, MAX_TRACKING_JUMP_MM, candidate);
                // The target from the initial template match is already expressed in calibrated
                // machine coordinates. If the refinement stage locks onto another loose part,
                // retaining that original position is safer than either following the new part or
                // aborting a valid pick. Bottom vision can correct the component after pickup.
                converged = true;
                break;
            }

            candidate = refined;
            if (residualMm <= MAX_FINAL_RESIDUAL_MM) {
                converged = true;
                break;
            }
        }

        if (!converged) {
            pickLocation = null;
            Logger.warn("LOOSE-PART refinement did not converge: feeder={}, limitMm={}",
                    getName(), MAX_FINAL_RESIDUAL_MM);
            throw new Exception("Feeder " + getName()
                    + ": Part position did not converge within the safe tolerance.");
        }

        pickLocation = candidate;
        Logger.info("LOOSE-PART feed result: feeder={}, pick={}", getName(), pickLocation);
    }

    @Override
    public boolean isPartHeightAbovePickLocation() {
        return true;
    }

    /**
     * Executes the vision pipeline to locate a part.
     * @param nozzle used nozzle
     * @return location or null
     * @throws Exception something went wrong
     */
    private Location locateFeederPart(Nozzle nozzle, Location startPoint,
            boolean refinement, Double lockedRotation) throws Exception {
        Camera camera = nozzle.getHead().getDefaultCamera();
        MovableUtils.moveToLocationAtSafeZ(camera, startPoint);
        camera.waitForCompletion(CompletionType.WaitForStillstand);
        try (CvPipeline pipeline = getPipeline()) {
            // Process the pipeline to extract RotatedRect results
            pipeline.setProperty("camera", camera);
            pipeline.setProperty("nozzle", nozzle);
            pipeline.setProperty("feeder", this);
            pipeline.process();
            // The initial pass uses the template-matched result to select a correctly oriented
            // part. During refinement, that pipeline branch can select a different "best" part.
            // Instead use all size-filtered rectangles and select the one nearest image center,
            // where the already locked target is expected after the camera move.
            String resultStageName = REFINEMENT_RECTS_STAGE_NAME;
            List<RotatedRect> results = (List<RotatedRect>) pipeline.getResult(resultStageName).model;
            if ((results == null) || results.isEmpty()) {
                //nothing found
                return null;
            }
            if (getPart() != null && "LED0805".equalsIgnoreCase(getPart().getId())) {
                Mat captured = pipeline.getExpectedResult(CAPTURE_STAGE_NAME).image;
                List<RotatedRect> faceUpResults = new ArrayList<>();
                for (RotatedRect candidate : results) {
                    double darkFraction = getCenterDarkFraction(captured, candidate);
                    boolean faceDown = darkFraction >= LED0805_FACE_DOWN_DARK_FRACTION;
                    Logger.info(
                            "LOOSE-PART LED0805 face check: center=({},{}), size={}x{}, angle={}, darkFraction={}, limit={}, faceDown={}",
                            candidate.center.x, candidate.center.y, candidate.size.width,
                            candidate.size.height, candidate.angle, darkFraction,
                            LED0805_FACE_DOWN_DARK_FRACTION, faceDown);
                    if (!faceDown) {
                        faceUpResults.add(candidate);
                    }
                }
                results = faceUpResults;
                if (results.isEmpty()) {
                    Logger.warn("LOOSE-PART LED0805: only face-down candidates found");
                    return null;
                }
            }
            // Find the closest result to the optical image center.
            results.sort((a, b) -> {
                Double da = Math.hypot(a.center.x - camera.getWidth() / 2.0,
                        a.center.y - camera.getHeight() / 2.0);
                Double db = Math.hypot(b.center.x - camera.getWidth() / 2.0,
                        b.center.y - camera.getHeight() / 2.0);
                return da.compareTo(db);
            });
            RotatedRect result = results.get(0);
            // The TVM802 moving-camera image is transformed into the desired visual orientation.
            // Compensate both transformed image axes locally to retain the already calibrated
            // machine-space tray coordinates.
            Location pixelOffsets = VisionUtils.getPixelCenterOffsets(camera,
                    result.center.x, result.center.y);
            pixelOffsets = pixelOffsets.derive(-pixelOffsets.getX(),
                    -pixelOffsets.getY(), null, null);
            Location partLocation = camera.getLocation().add(pixelOffsets);
            // Get the result's Location
            // Update the location with the result's rotation
            // The TVM802 image is vertically flipped into the correct visual orientation. This
            // reverses the OpenCV image angle, so use it directly to preserve machine rotation.
            double partRotation = lockedRotation == null
                    ? result.angle + getLocation().getRotation() : lockedRotation;
            partLocation = partLocation.derive(null, null, null, partRotation);
            // Update the location with the correct Z, which is the configured Location's Z.
            partLocation =
                    partLocation.derive(null, null,
                            this.location.convertToUnits(partLocation.getUnits()).getZ(),
                            null);
            Logger.info(
                    "LOOSE-PART vision result: feeder={}, mode={}, stage={}, pixelX={}, pixelY={}, width={}, height={}, angle={}, lockedRotation={}, machine={}",
                    getName(), refinement ? "refinement" : "initial", resultStageName,
                    result.center.x, result.center.y, result.size.width, result.size.height,
                    result.angle, lockedRotation, partLocation);
            MainFrame.get().getCameraViews().getCameraView(camera)
            .showFilteredImage(OpenCvUtils.toBufferedImage(pipeline.getWorkingImage()), 250);
            
            return checkIfInInitialView(camera, partLocation);
        }
    }

    /**
     * Measures the fraction of very dark pixels in the central area of a loose LED. The correct
     * emitting face has only a small die mark, while the reverse face has a large dark triangular
     * polarity arrow. The threshold is relative to the candidate's own bright-body percentile, so
     * it remains stable when tray illumination changes.
     */
    private double getCenterDarkFraction(Mat source, RotatedRect rect) {
        if (source == null || source.empty()) {
            return 0.0;
        }
        Mat gray = new Mat();
        if (source.channels() == 1) {
            source.copyTo(gray);
        }
        else {
            Imgproc.cvtColor(source, gray, Imgproc.COLOR_BGR2GRAY);
        }
        try {
            double angle = Math.toRadians(rect.angle);
            double cos = Math.cos(angle);
            double sin = Math.sin(angle);
            double halfWidth = Math.max(1.0, rect.size.width * 0.28);
            double halfHeight = Math.max(1.0, rect.size.height * 0.28);
            int radius = (int) Math.ceil(Math.hypot(halfWidth, halfHeight));
            int minX = Math.max(0, (int) Math.floor(rect.center.x - radius));
            int maxX = Math.min(gray.cols() - 1, (int) Math.ceil(rect.center.x + radius));
            int minY = Math.max(0, (int) Math.floor(rect.center.y - radius));
            int maxY = Math.min(gray.rows() - 1, (int) Math.ceil(rect.center.y + radius));
            List<Integer> pixels = new ArrayList<>();
            for (int y = minY; y <= maxY; y++) {
                for (int x = minX; x <= maxX; x++) {
                    double dx = x - rect.center.x;
                    double dy = y - rect.center.y;
                    double localX = dx * cos + dy * sin;
                    double localY = -dx * sin + dy * cos;
                    if (Math.abs(localX) <= halfWidth && Math.abs(localY) <= halfHeight) {
                        pixels.add((int) Math.round(gray.get(y, x)[0]));
                    }
                }
            }
            if (pixels.isEmpty()) {
                return 0.0;
            }
            Collections.sort(pixels);
            int brightReference = pixels.get((int) Math.floor((pixels.size() - 1) * 0.75));
            double darkLimit = brightReference * 0.55;
            int darkPixels = 0;
            for (int value : pixels) {
                if (value < darkLimit) {
                    darkPixels++;
                }
            }
            return darkPixels / (double) pixels.size();
        }
        finally {
            gray.release();
        }
    }

    /**
     * Checks if the testLocation is inside the camera view starting on the feeder location.
     * Avoids to run outside the initial area if a bad pipeline repeated detects the parts
     * on one edge of the field of view, even after moving the camera to the location.
     * @param camera the used camera
     * @param testLocation the location to test
     * @return the testLocation, or null if outside the initial field of view
     */
    private Location checkIfInInitialView(Camera camera, Location testLocation) {
        // just make sure, the vision did not "run away" => outside of the initial camera range
        // should never happen, but with badly dialed in pipelines ...
        double distanceX = Math.abs(this.location.convertToUnits(LengthUnit.Millimeters).getX() - testLocation.convertToUnits(LengthUnit.Millimeters).getX());
        double distanceY = Math.abs(this.location.convertToUnits(LengthUnit.Millimeters).getY() - testLocation.convertToUnits(LengthUnit.Millimeters).getY());
        
        // if moved more than the half of the camera picture size => something went wrong => return no result
        if (distanceX > camera.getUnitsPerPixelAtZ().convertToUnits(LengthUnit.Millimeters).getX() * camera.getWidth() / 2
                || distanceY > camera.getUnitsPerPixelAtZ().convertToUnits(LengthUnit.Millimeters).getY() * camera.getHeight() / 2) {
            System.err.println("Vision outside of the initial area");
            return null;
        }        
        return testLocation;
    }

    /**
     * Returns if the feeder can take back a part.
     * Makes the assumption, that after each feed a pick followed,
     * so the area around the pickLocation is now empty.
     */
    @Override
    public boolean canTakeBackPart() {
        return (pickLocation != null);
    }

    @Override
    public void takeBackPart(Nozzle nozzle) throws Exception {
        super.takeBackPart(nozzle);
        putPartBack(nozzle);
        // set pickLocation to null, avoid putting a second part on the same location
        pickLocation = null;
    }

    
    public CvPipeline getPipeline() {
        return pipeline;
    }

    public void resetPipeline() {
        pipeline = createDefaultPipeline();
    }

    public CvPipeline getTrainingPipeline() {
        return trainingPipeline;
    }

    public void resetTrainingPipeline() {
        trainingPipeline = createDefaultTrainingPipeline();
    }

    @Override
    public Wizard getConfigurationWizard() {
        return new AdvancedLoosePartFeederConfigurationWizard(this);
    }

    @Override
    public String getPropertySheetHolderTitle() {
        return getClass().getSimpleName() + " " + getName();
    }

    @Override
    public PropertySheetHolder[] getChildPropertySheetHolders() {
        return null;
    }

    @Override
    public PropertySheet[] getPropertySheets() {
        return new PropertySheet[] {new PropertySheetWizardAdapter(getConfigurationWizard())};
    }

    @Override
    public Action[] getPropertySheetHolderActions() {
        return null;
    }

    public static CvPipeline createDefaultPipeline() {
        try {
            String xml = IOUtils.toString(AdvancedLoosePartFeeder.class
                    .getResource("AdvancedLoosePartFeeder-DefaultPipeline.xml"));
            return new CvPipeline(xml);
        }
        catch (Exception e) {
            throw new Error(e);
        }
    }
    
    public static CvPipeline createDefaultTrainingPipeline() {
        try {
            String xml = IOUtils.toString(AdvancedLoosePartFeeder.class
                    .getResource("AdvancedLoosePartFeeder-DefaultTrainingPipeline.xml"));
            return new CvPipeline(xml);
        }
        catch (Exception e) {
            throw new Error(e);
        }
    }
}
