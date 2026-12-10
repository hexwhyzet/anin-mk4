import React from 'react'

// the design-system bundle is a plain script that reads React from window
;(window as unknown as { React: typeof React }).React = React
