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

import java.awt.Point;
import java.awt.image.BufferedImage;
import java.beans.PropertyChangeListener;
import java.beans.PropertyChangeSupport;
import java.io.File;
import java.io.IOException;

import javax.imageio.ImageIO;
import javax.swing.Action;

import org.openpnp.ConfigurationListener;
import org.openpnp.gui.support.Wizard;
import org.openpnp.machine.reference.ReferenceFeeder;
import org.openpnp.machine.reference.feeder.wizards.ReferenceDragFeederConfigurationWizard;
import org.openpnp.machine.tvm802.TVM802Driver;
import org.openpnp.machine.reference.vision.OpenCvVisionProvider;
import org.openpnp.model.Configuration;
import org.openpnp.model.Length;
import org.openpnp.model.LengthUnit;
import org.openpnp.model.Location;
import org.openpnp.model.Rectangle;
import org.openpnp.spi.Actuator;
import org.openpnp.spi.Camera;
import org.openpnp.spi.Head;
import org.openpnp.spi.Nozzle;
import org.openpnp.spi.PropertySheetHolder;
import org.openpnp.spi.VisionProvider;
import org.openpnp.spi.base.AbstractActuator;
import org.openpnp.spi.base.AbstractActuator.ActuatorCoordinationEnumType;
import org.openpnp.util.MovableUtils;
import org.openpnp.util.Utils2D;
import org.pmw.tinylog.Logger;
import org.simpleframework.xml.Attribute;
import org.simpleframework.xml.Element;
import org.simpleframework.xml.core.Persist;

/**
 * Vision System Description
 * 
 * The Vision Operation is defined as moving the Camera to the defined Pick Location, performing a
 * template match against the Template Image bound by the Area of Interest and then storing the
 * offsets from the Pick Location to the matched image as Vision Offsets.
 * 
 * The feed operation consists of: 1. Apply the Vision Offsets to the Feed Start Location and Feed
 * End Location. 2. Feed the tape with the modified Locations. 3. Perform the Vision Operation. 4.
 * Apply the new Vision Offsets to the Pick Location and return the Pick Location for Picking.
 * 
 * This leaves the head directly above the Pick Location, which means that when the Feeder is then
 * commanded to pick the Part it only needs to move the distance of the Vision Offsets and do the
 * pick. The Vision Offsets are then used in the next feed operation to be sure to hit the tape at
 * the right position.
 */
public class ReferenceDragFeeder extends ReferenceFeeder {


    private final PropertyChangeSupport propertyChangeSupport = new PropertyChangeSupport(this);

    @Element
    protected Location feedStartLocation = new Location(LengthUnit.Millimeters);
    @Element
    protected Location feedEndLocation = new Location(LengthUnit.Millimeters);
    @Element(required = false)
    private Length partPitch = new Length(4, LengthUnit.Millimeters);
    @Element(required = false)
    protected double feedSpeed = 1.0;
    @Element(required = false)
    protected double peelSpeed = 1.0;
    @Element(required = false)
    protected double peelPull = 1.0;
    @Attribute(required = false)
    protected String actuatorName;
    @Attribute(required = false)
    protected String peelOffActuatorName;
    @Element(required = false)
    protected Vision vision = new Vision();
    @Element(required = false)
    protected Length backoffDistance = new Length(0, LengthUnit.Millimeters);    

    private double feededCount = 0;
    private double partsPitchX = -2; //-2mm for 0402
    private double partsPitchY = 0;

    /*
     * visionOffset contains the difference between where the part was expected to be and where it
     * is. Subtracting these offsets from the pickLocation produces the correct pick location.
     * Likewise, subtracting the offsets from the feedStart and feedEndLocations should produce the
     * correct feed locations.
     */
    protected Location visionOffset;
    protected Location partPick;

    public ReferenceDragFeeder() {
        // This direct attempt covers feeders created from the UI after the
        // machine configuration is already loaded.
        applyConfiguredDefaultPickZ();
        // This second attempt covers feeders restored while machine.xml is
        // still being deserialized. XML first restores their stored location;
        // configurationComplete then fills only an unset (zero) Z.
        Configuration.get().addListener(new ConfigurationListener.Adapter() {
            @Override
            public void configurationComplete(Configuration configuration) throws Exception {
                applyConfiguredDefaultPickZ();
            }
        });
    }

    private void applyConfiguredDefaultPickZ() {
        if (location == null || location.getZ() != 0.0
                || Configuration.get().getMachine() == null) {
            return;
        }
        for (org.openpnp.spi.Driver driver : Configuration.get().getMachine().getDrivers()) {
            if (driver instanceof TVM802Driver) {
                double defaultPickZ = ((TVM802Driver) driver).getDefaultFeederPickZ();
                if (Double.isFinite(defaultPickZ)) {
                    location = location.derive(null, null, defaultPickZ, null);
                    Logger.info("Drag feeder {}: applied configured default pick Z {} mm",
                            getName(), defaultPickZ);
                }
                return;
            }
        }
    }

    @Override
    public Location getPickLocation() throws Exception {
        Location pickLocation = location;

        if (partPitch.convertToUnits(LengthUnit.Millimeters).getValue() == 2 && partPick != null) {
			pickLocation = pickLocation.add(partPick);
		}

        if (vision.isEnabled() && visionOffset != null) {
			pickLocation = pickLocation.subtract(visionOffset);
        }

        return pickLocation;
    }

    @Override
    public void feed(Nozzle nozzle) throws Exception {
        Logger.debug("feed({})", nozzle);

        if (actuatorName == null) {
            throw new Exception("No actuator name set.");
        }


        Head head = nozzle.getHead();

        /*
         * TODO: We can optimize the feed process: If we are already higher than the Z we will move
         * to to index plus the height of the tape, we don't need to Safe Z first. There is also
         * probably no reason to Safe Z after extracting the pin since if the tool was going to hit
         * it would have already hit.
         */

        Actuator actuator = head.getActuatorByName(actuatorName);

        if (actuator == null) {
            throw new Exception(String.format("No Actuator found with name %s on feed Head %s",
                    actuatorName, head.getName()));
        }
        if (actuator instanceof AbstractActuator) {
            ((AbstractActuator) actuator).setCoordinatedBeforeActuateEnum(
                    ActuatorCoordinationEnumType.None);
        }

		Actuator peelOffActuator = null;

		if (peelOffActuatorName != null) {
			peelOffActuator = head.getActuatorByName(peelOffActuatorName);

	        if (peelOffActuator == null) {
	            throw new Exception(String.format("No Actuator found with name %s on feed Head %s",
						peelOffActuatorName, head.getName()));
	        }
		}

        head.moveToSafeZ();

        if (vision.isEnabled()) {
            if (visionOffset == null) {
                // The first image is the empty pocket that has already been picked. Locate it to
                // correct the pin coordinates, but do not require a component to be present.
                Logger.debug("First feed: locating empty previous pocket for pin correction.");
                visionOffset = getVisionOffsets(head, location, false);
                feededCount = 0;
            }
            Logger.debug("visionOffsets " + visionOffset);
        }

        // Now we have visionOffsets (if we're using them) so we
        // need to create a local, offset version of the feedStartLocation,
        // feedEndLocation.

        if (feededCount == 0) {
            Location feedStartLocation = this.feedStartLocation;
            Location feedEndLocation = this.feedEndLocation;
	        if (vision.isEnabled() && visionOffset != null) {
	            feedStartLocation = feedStartLocation.subtract(visionOffset);
	            Logger.debug("New drag distance with visionOffset " + feedStartLocation.subtract(feedEndLocation));
	        }

	        // Move the actuator to the feed start location.
	        Logger.info("Drag feeder: approach start");
	        actuator.moveTo(feedStartLocation.derive(null, null, Double.NaN, Double.NaN));
	        Logger.info("Drag feeder: approach complete");

	        // extend the pin
	        Logger.info("Drag feeder: prick pin down command");
	        actuator.getDriver().actuate(actuator, true);
	        Logger.info("Drag feeder: prick pin down complete");

	        // drag the tape
	        Logger.info("Drag feeder: tape drag start");
	        if (actuator.getDriver() instanceof TVM802Driver) {
	            ((TVM802Driver) actuator.getDriver()).prepareSynchronizedFeed(
	                    peelSpeed, peelPull);
	        }
	        // Tape feed has its own per-feeder speed. It must not follow the
	        // machine-wide transport speed slider.
	        actuator.moveTo(feedEndLocation, feedSpeed);
	        Logger.info("Drag feeder: tape drag complete");

			if (peelOffActuator != null) {
				// peel off before backoff
				peelOffActuator.actuate(true);
				peelOffActuator.actuate(false);
			}

	        // backoff to release tension from the pin
	        if (backoffDistance.getValue() != 0) {
	            Location backoffLocation = Utils2D.getPointAlongLine(feedEndLocation, feedStartLocation, backoffDistance);
	            actuator.moveTo(backoffLocation, feedSpeed * actuator.getHead().getMachine().getSpeed());
	        }

	        // retract the pin
	        Logger.info("Drag feeder: prick pin up command");
	        actuator.getDriver().actuate(actuator, false);
	        Logger.info("Drag feeder: prick pin up complete");
            
            // evaluate for backwards compatibility
            if(this.isPart0402() == true){
                partPitch = new Length(2, LengthUnit.Millimeters);
            }

	        if (partPitch.convertToUnits(LengthUnit.Millimeters).getValue() == 2) {
				// can change it to "feededCount = parts_count_userSettings;"
				feededCount = 2;
	        }
        } 
        else {
			Logger.debug("Multi parts drag feeder: skipping drag " + feededCount);
        }


        head.moveToSafeZ();

        if (feededCount > 0) {
            feededCount--;
            if (feededCount > 0) {
                partPick = new Location(LengthUnit.Millimeters, partsPitchX * feededCount,
                        partsPitchY * feededCount, 0, 0);
            } 
            else {
                partPick = null;
            }
        }

        if (vision.isEnabled()) {
            visionOffset = getVisionOffsets(head, location, true);

            Logger.debug("final visionOffsets " + visionOffset);

            Logger.debug("Modified pickLocation {}", location.subtract(visionOffset));
        }
    }

    // TODO: Throw an Exception if vision fails.
    private Location getVisionOffsets(Head head, Location pickLocation) throws Exception {
        return getVisionOffsets(head, pickLocation, true);
    }

    private Location getVisionOffsets(Head head, Location pickLocation,
            boolean requireComponent) throws Exception {
        Logger.debug("getVisionOffsets({}, {})", head.getName(), pickLocation);
        // Use the same (moving) camera that is shown by the feeder wizard. This
        // matters on heads with more than one camera: choosing the last camera
        // in the list can apply the calibration of a different camera.
        Camera camera = head.getDefaultCamera();
        if (camera == null || camera.getVisionProvider() == null) {
            camera = null;
            for (Camera c : head.getCameras()) {
                if (c.getVisionProvider() != null) {
                    camera = c;
                    break;
                }
            }
        }

        if (camera == null) {
            throw new Exception("No vision capable camera found on head.");
        }
        
        if (vision.getTemplateImage() == null) {
            throw new Exception("Template image is required when vision is enabled.");
        }
        
        if (vision.getAreaOfInterest().getWidth() == 0 || vision.getAreaOfInterest().getHeight() == 0) {
            throw new Exception("Area of Interest is required when vision is enabled.");
        }

        // Position the camera over the pick location.
        Logger.debug("Move camera to pick location.");
        MovableUtils.moveToLocationAtSafeZ(camera, pickLocation);

        // Move the camera to be in focus over the pick location.
        // head.moveTo(head.getX(), head.getY(), z, head.getC());

        VisionProvider visionProvider = camera.getVisionProvider();

        Rectangle aoi = getVision().getAreaOfInterest();

        // Older or manually selected AOIs can extend a few pixels beyond the actual camera frame
        // (for example y=2, height=480 on a 640x480 frame). OpenCV otherwise throws an opaque
        // rowRange/colRange assertion. Clamp it to the current frame and report invalid remnants.
        int frameWidth = camera.getWidth();
        int frameHeight = camera.getHeight();
        int aoiX = Math.max(0, aoi.getX());
        int aoiY = Math.max(0, aoi.getY());
        int aoiRight = Math.min(frameWidth, aoi.getX() + aoi.getWidth());
        int aoiBottom = Math.min(frameHeight, aoi.getY() + aoi.getHeight());
        if (aoiRight <= aoiX || aoiBottom <= aoiY) {
            throw new Exception(String.format(
                    "Drag feeder %s: Area of Interest is outside the %dx%d camera frame.",
                    getName(), frameWidth, frameHeight));
        }
        Rectangle clampedAoi = new Rectangle(aoiX, aoiY, aoiRight - aoiX,
                aoiBottom - aoiY);
        if (clampedAoi.getX() != aoi.getX() || clampedAoi.getY() != aoi.getY()
                || clampedAoi.getWidth() != aoi.getWidth()
                || clampedAoi.getHeight() != aoi.getHeight()) {
            Logger.warn("Drag feeder {}: clamped AOI {} to {} for {}x{} camera frame",
                    getName(), aoi, clampedAoi, frameWidth, frameHeight);
            vision.setAreaOfInterest(clampedAoi);
            aoi = clampedAoi;
        }

        // Perform the template match
        Logger.debug("Perform template match.");
        Point[] matchingPoints;
        if (visionProvider instanceof OpenCvVisionProvider) {
            matchingPoints = ((OpenCvVisionProvider) visionProvider).locateTemplateMatches(
                    aoi.getX(), aoi.getY(), aoi.getWidth(), aoi.getHeight(), 0, 0,
                    vision.getTemplateImage(), requireComponent
                            ? OpenCvVisionProvider.FEEDER_TEMPLATE_MIN_CERTAINTY : 0.0);
        }
        else {
            matchingPoints = visionProvider.locateTemplateMatches(aoi.getX(), aoi.getY(),
                    aoi.getWidth(), aoi.getHeight(), 0, 0, vision.getTemplateImage());
        }

        if (matchingPoints == null || matchingPoints.length == 0) {
            throw new Exception(String.format(
                    "Drag feeder %s: component was not found by the moving camera in AOI "
                            + "x=%d, y=%d, width=%d, height=%d.",
                    getName(), aoi.getX(), aoi.getY(), aoi.getWidth(), aoi.getHeight()));
        }

        // Get the best match from the array
        Point match = matchingPoints[0];

        // match now contains the position, in pixels, from the top left corner
        // of the image to the top left corner of the match. We are interested in
        // knowing how far from the center of the image the center of the match is.
        double imageWidth = camera.getWidth();
        double imageHeight = camera.getHeight();
        double templateWidth = vision.getTemplateImage().getWidth();
        double templateHeight = vision.getTemplateImage().getHeight();
        double matchX = match.x;
        double matchY = match.y;

        Logger.debug("matchX {}, matchY {}", matchX, matchY);

        // Adjust the match x and y to be at the center of the match instead of
        // the top left corner.
        matchX += (templateWidth / 2);
        matchY += (templateHeight / 2);

        Logger.debug("centered matchX {}, matchY {}", matchX, matchY);

        // Calculate the difference between the center of the image to the
        // center of the match.
        double offsetX = (imageWidth / 2) - matchX;
        double offsetY = (imageHeight / 2) - matchY;

        Logger.debug("offsetX {}, offsetY {}", offsetX, offsetY);

        // Invert the Y offset because images count top to bottom and the Y
        // axis of the machine counts bottom to top.
        offsetY *= -1;

        Logger.debug("negated offsetX {}, offsetY {}", offsetX, offsetY);

        // And convert pixels to units
        Location unitsPerPixel = camera.getUnitsPerPixelAtZ();
        if (unitsPerPixel == null || !Double.isFinite(unitsPerPixel.getX())
                || !Double.isFinite(unitsPerPixel.getY()) || unitsPerPixel.getX() == 0
                || unitsPerPixel.getY() == 0) {
            throw new Exception(String.format(
                    "Drag feeder %s: moving camera Units per Pixel calibration is missing or invalid.",
                    getName()));
        }
        offsetX *= unitsPerPixel.getX();
        offsetY *= unitsPerPixel.getY();

        Logger.debug("final, in camera units offsetX {}, offsetY {}", offsetX, offsetY);

        return new Location(unitsPerPixel.getUnits(), offsetX, offsetY, 0, 0);
    }

    @Override
    public String toString() {
        return String.format("ReferenceTapeFeeder id %s", id);
    }

	public void resetVisionOffsets() {
		if (visionOffset != null) {
			visionOffset = null;
			Logger.debug("resetVisionOffsets " + visionOffset);
		}

		partPick = null;
	}

	public boolean isPart0402() {
		return this.getPart() != null
		        && (this.getPart().getPackage().getId().contains("C0402")
				|| this.getPart().getPackage().getId().contains("R0402"));
	}

    public Location getFeedStartLocation() {
        return feedStartLocation;
    }

    public void setFeedStartLocation(Location feedStartLocation) {
        this.feedStartLocation = feedStartLocation;
    }

    public Location getFeedEndLocation() {
        return feedEndLocation;
    }

    public void setFeedEndLocation(Location feedEndLocation) {
        this.feedEndLocation = feedEndLocation;
    }

    public Length getPartPitch() {
        return partPitch;
    }

    public void setPartPitch(Length partPitch) {
        this.partPitch = partPitch;
    }

    public Double getFeedSpeed() {
        return feedSpeed;
    }

    public void setFeedSpeed(Double feedSpeed) {
        this.feedSpeed = clampFactor(feedSpeed, 0.01, 1.0);
    }

    public Double getPeelSpeed() {
        return peelSpeed;
    }

    public void setPeelSpeed(Double peelSpeed) {
        this.peelSpeed = clampFactor(peelSpeed, 0.01, 1.0);
    }

    public Double getPeelPull() {
        return peelPull;
    }

    public void setPeelPull(Double peelPull) {
        this.peelPull = clampFactor(peelPull, 0.5, 1.5);
    }

    private static double clampFactor(Double value, double minimum, double maximum) {
        if (value == null || value.isNaN() || value.isInfinite()) {
            return 1.0;
        }
        return Math.max(minimum, Math.min(maximum, value));
    }

    public String getActuatorName() {
        return actuatorName;
    }

    public void setActuatorName(String actuatorName) {
        String oldValue = this.actuatorName;
        this.actuatorName = actuatorName;
        propertyChangeSupport.firePropertyChange("actuatorName", oldValue, actuatorName);
    }

    public String getPeelOffActuatorName() {
        return peelOffActuatorName;
    }

    public void setPeelOffActuatorName(String actuatorName) {
        String oldValue = this.peelOffActuatorName;
        this.peelOffActuatorName = actuatorName;
        propertyChangeSupport.firePropertyChange("actuatorName", oldValue, actuatorName);
    }

    public Length getBackoffDistance() {
        return backoffDistance;
    }

    public void setBackoffDistance(Length backoffDistance) {
        this.backoffDistance = backoffDistance;
    }

    public Vision getVision() {
        return vision;
    }

    public void setVision(Vision vision) {
        this.vision = vision;
    }

    public void addPropertyChangeListener(PropertyChangeListener listener) {
        propertyChangeSupport.addPropertyChangeListener(listener);
    }

    public void addPropertyChangeListener(String propertyName, PropertyChangeListener listener) {
        propertyChangeSupport.addPropertyChangeListener(propertyName, listener);
    }

    public void removePropertyChangeListener(PropertyChangeListener listener) {
        propertyChangeSupport.removePropertyChangeListener(listener);
    }

    public void removePropertyChangeListener(String propertyName, PropertyChangeListener listener) {
        propertyChangeSupport.removePropertyChangeListener(propertyName, listener);
    }

    @Override
    public Wizard getConfigurationWizard() {
        return new ReferenceDragFeederConfigurationWizard(this);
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
    public Action[] getPropertySheetHolderActions() {
        return null;
    }

    public static class Vision {
        @Attribute(required = false)
        private boolean enabled;
        @Attribute(required = false)
        private String templateImageName;
        @Element(required = false)
        private Rectangle areaOfInterest = new Rectangle();
        @Element(required = false)
        private Location templateImageTopLeft = new Location(LengthUnit.Millimeters);
        @Element(required = false)
        private Location templateImageBottomRight = new Location(LengthUnit.Millimeters);

        private BufferedImage templateImage;
        private boolean templateImageDirty;

        public Vision() {
            Configuration.get().addListener(new ConfigurationListener.Adapter() {
                @Override
                public void configurationComplete(Configuration configuration) throws Exception {
                    if (templateImageName != null) {
                        File file = configuration.getResourceFile(Vision.this.getClass(),
                                templateImageName);
                        templateImage = ImageIO.read(file);
                    }
                }
            });
        }

        @SuppressWarnings("unused")
        @Persist
        private void persist() throws IOException {
            if (templateImageDirty) {
                File file = null;
                if (templateImageName != null) {
                    file = Configuration.get().getResourceFile(this.getClass(), templateImageName);
                }
                else {
                    file = Configuration.get().createResourceFile(this.getClass(), "tmpl_", ".png");
                    templateImageName = file.getName();
                }
                ImageIO.write(templateImage, "png", file);
                templateImageDirty = false;
            }
        }

        public boolean isEnabled() {
            return enabled;
        }

        public void setEnabled(boolean enabled) {
            this.enabled = enabled;
        }

        public BufferedImage getTemplateImage() {
            return templateImage;
        }

        public void setTemplateImage(BufferedImage templateImage) {
            if (templateImage != this.templateImage) {
                this.templateImage = templateImage;
                templateImageDirty = true;
            }
        }

        public Rectangle getAreaOfInterest() {
            return areaOfInterest;
        }

        public void setAreaOfInterest(Rectangle areaOfInterest) {
            this.areaOfInterest = areaOfInterest;
        }

        public Location getTemplateImageTopLeft() {
            return templateImageTopLeft;
        }

        public void setTemplateImageTopLeft(Location templateImageTopLeft) {
            this.templateImageTopLeft = templateImageTopLeft;
        }

        public Location getTemplateImageBottomRight() {
            return templateImageBottomRight;
        }

        public void setTemplateImageBottomRight(Location templateImageBottomRight) {
            this.templateImageBottomRight = templateImageBottomRight;
        }
    }
}
