import './ds-react' // must run before the bundle below
import '../../design-system/tokens.css'
import '../../design-system/components/bundle.css'
import '../../design-system/components/bundle.js'
import type { ReactElement, ReactNode } from 'react'
import type * as P from '../../design-system/components/index'

type C<T> = (props: T) => ReactElement

type DS = {
  Shell: C<P.ShellProps>
  PageHead: C<P.PageHeadProps>
  AppHeader: C<P.AppHeaderProps>
  NavTabs: C<P.NavTabsProps>
  EStop: C<P.EStopProps>
  StatusChip: C<P.StatusChipProps>
  Notice: C<P.NoticeProps>
  Panel: C<P.PanelProps>
  Button: C<P.ButtonProps>
  Segmented: <T extends string | number>(props: P.SegmentedProps<T>) => ReactElement
  Input: C<P.InputProps>
  Select: C<P.SelectProps>
  Checkbox: C<P.CheckboxProps>
  Slider: C<P.SliderProps>
  RangeBar: C<P.RangeBarProps>
  JointRow: C<P.JointRowProps>
  Readout: C<P.ReadoutProps>
  Readouts: C<{ children?: ReactNode }>
  Table: C<P.TableProps>
  Stages: C<P.StagesProps>
  SaveBar: C<P.SaveBarProps>
  CameraView: C<P.CameraViewProps>
  LogView: C<P.LogViewProps>
  Icon: C<P.IconProps>
  format: (v: number | null | undefined, digits?: number) => string
}

export const {
  Shell, PageHead, AppHeader, NavTabs, EStop, StatusChip, Notice, Panel, Button, Segmented, Input, Select, Checkbox,
  Slider, RangeBar, JointRow, Readout, Readouts, Table, Stages, SaveBar, CameraView, LogView, format,
} = (window as unknown as { AR4: DS }).AR4
