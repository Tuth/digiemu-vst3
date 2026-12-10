# Third-party code

The plugin as a whole is GPL-2.0 (see LICENSE): its engine is a C++ port of
digiemu, and the patched Unicorn (QEMU) is linked into it.

| Part | Licence | Source |
|---|---|---|
| digiemu (the emulator this ports) | GPL-2.0 | https://github.com/elekloader/digiemu |
| Unicorn 2.1.4 (QEMU), patched | GPL-2.0 | https://github.com/unicorn-engine/unicorn + `patches/` here |
| Capstone 5.0.7 | BSD-3-Clause | https://github.com/capstone-engine/capstone |
| VST 3 SDK 3.8 | MIT, (c) Steinberg Media Technologies GmbH | https://github.com/steinbergmedia/vst3sdk |

VST is a registered trademark of Steinberg Media Technologies GmbH.
Elektron, Digitone and Digitakt are trademarks of Elektron. This project is
not affiliated with Elektron and contains none of its firmware.

## Capstone licence

    This is the software license for Capstone disassembly framework.
    Capstone has been designed & implemented by Nguyen Anh Quynh <aquynh@gmail.com>
    
    See http://www.capstone-engine.org for further information.
    
    Copyright (c) 2013, COSEINC.
    All rights reserved.
    
    Redistribution and use in source and binary forms, with or without
    modification, are permitted provided that the following conditions are met:
    
    * Redistributions of source code must retain the above copyright notice,
      this list of conditions and the following disclaimer.
    * Redistributions in binary form must reproduce the above copyright notice,
      this list of conditions and the following disclaimer in the documentation
      and/or other materials provided with the distribution.
    * Neither the name of the developer(s) nor the names of its
      contributors may be used to endorse or promote products derived from this
      software without specific prior written permission.
    
    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
    AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
    IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
    ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
    LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
    CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
    SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
    INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
    CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
    ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
    POSSIBILITY OF SUCH DAMAGE.

## VST 3 SDK licence

    MIT License
    
    Copyright (c) 2026, Steinberg Media Technologies GmbH
    
    Permission is hereby granted, free of charge, to any person obtaining a copy
    of this software and associated documentation files (the "Software"), to deal
    in the Software without restriction, including without limitation the rights
    to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
    copies of the Software, and to permit persons to whom the Software is
    furnished to do so, subject to the following conditions:
    
    The above copyright notice and this permission notice shall be included in all
    copies or substantial portions of the Software.
    
    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
    IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
    FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
    AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
    LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
    OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
    SOFTWARE.
    
