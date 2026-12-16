// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import type { CSSProperties, ReactElement } from "react";
import dashboardPng from "../../images/dashboard.png";
import trajectoryPng from "../../images/Trajactory.png";
import processPng from "../../images/Process.png";
import resultPng from "../../images/Result.png";
import gpsPpkPng from "../../images/GPS-PPK.png";
import adminPng from "../../images/Admin.png";
import helpPng from "../../images/help.png";
import newProjectPng from "../../images/New Project.png";
import folderPng from "../../images/folder.png";
import imagePng from "../../images/image.png";
import addImagesPng from "../../images/Add Images.png";
import positionPng from "../../images/Position.png";
import sharpenPng from "../../images/sharpen.png";
import cameraPng from "../../images/camera.png";
import heightPng from "../../images/height.png";
import droneDataPng from "../../images/Drone data.png";
import droneModelPng from "../../images/Drone model.png";
import rinexPng from "../../images/Convert to RINEX.png";
import reportPng from "../../images/Report.png";
import downloadPng from "../../images/download.png";

export type IcoProps = { size?: number; className?: string; style?: CSSProperties };
export type Ico = (props: IcoProps) => ReactElement;

/** Picture icon with the same call shape as the lucide icons (size = pixels), keeping its own colours. */
function make(src: string): Ico {
  return function PicIcon({ size = 16, className, style }: IcoProps) {
    return <img src={src} width={size} height={size} alt="" draggable={false} className={className} style={{ objectFit: "contain", flex: "none", ...style }} />;
  };
}

export const DashboardIco = make(dashboardPng);
export const TrajectoryIco = make(trajectoryPng);
export const ProcessIco = make(processPng);
export const ResultsIco = make(resultPng);
export const GpsPpkIco = make(gpsPpkPng);
export const AccountIco = make(adminPng);
export const HelpIco = make(helpPng);
export const NewProjectIco = make(newProjectPng);
export const FolderIco = make(folderPng);
export const PhotoIco = make(imagePng);
export const AddPhotosIco = make(addImagesPng);
export const PositionIco = make(positionPng);
export const SharpnessIco = make(sharpenPng);
export const CameraIco = make(cameraPng);
export const HeightIco = make(heightPng);
export const DroneDataIco = make(droneDataPng);
export const DroneModelIco = make(droneModelPng);
export const RinexIco = make(rinexPng);
export const ReportIco = make(reportPng);
export const DownloadIco = make(downloadPng);
