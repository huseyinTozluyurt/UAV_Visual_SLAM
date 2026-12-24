import { createRoot } from 'react-dom/client'
import '@fontsource/stix-two-text/400.css'
import '@fontsource/stix-two-text/400-italic.css'
import '@fontsource/stix-two-text/600.css'
import 'katex/dist/katex.min.css'
import './paper.css'
import Paper from './Paper.jsx'

createRoot(document.getElementById('root')).render(<Paper />)
